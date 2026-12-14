#!/usr/bin/env python3
"""Build the bundled TETRA decoder; download only the separate ETSI codec."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]
DEPS = ROOT / '.deps' / 'tetra'
CODEC_URL = ('https://www.etsi.org/deliver/etsi_en/300300_300399/30039502/'
             '01.03.01_60/en_30039502v010301p0.zip')
CODEC_SHA256 = '1fe18c4773c8ccb52ef23ca5b4a0b0841b38d54ddd5d9c7d86eb8b060f132f39'
CODEC_FILES = ('cdec_tet', 'sub_cd', 'tetra_op', 'sdec_tet', 'sub_sc_d',
               'sub_dsp', 'fbas_tet', 'fexp_tet', 'fmat_tet')


def run(*args, cwd=ROOT, **kwargs):
    subprocess.run(args, cwd=cwd, check=True, **kwargs)


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_sources():
    third_party = ROOT / 'third_party'
    manifest = json.loads((third_party / 'tetra-sources.json').read_text())
    for component in manifest['components']:
        for entry in component['files']:
            path = third_party / entry['path']
            if not path.is_file() or sha256(path) != entry['sha256']:
                raise RuntimeError(f'Sorgente TETRA assente o modificato: {path}')


def verify_archive(path):
    if not path.is_file() or sha256(path) != CODEC_SHA256:
        raise RuntimeError(f'Checksum SHA-256 del codec ETSI non valido: {path}')


def ensure_archive(supplied=None):
    DEPS.mkdir(parents=True, exist_ok=True)
    archive = DEPS / 'etsi-codec.zip'
    if supplied is not None:
        source = Path(supplied).expanduser().resolve()
        verify_archive(source)
        if source != archive.resolve():
            shutil.copyfile(source, archive)
        print(f'Codec ETSI: archivio locale verificato ({archive})', flush=True)
    elif archive.exists():
        verify_archive(archive)
        print(f'Codec ETSI: riuso archivio verificato ({archive})', flush=True)
    else:
        print(f'Codec ETSI: download da {CODEC_URL}', flush=True)
        handle, name = tempfile.mkstemp(prefix='etsi-', suffix='.part', dir=DEPS)
        os.close(handle)
        download = Path(name)
        try:
            run('curl', '--fail', '--location', '--proto', '=https',
                '--connect-timeout', '15', '--max-time', '120', '--retry', '2',
                CODEC_URL, '-o', str(download))
            verify_archive(download)
            download.replace(archive)
        finally:
            download.unlink(missing_ok=True)
    return archive


def extract_codec(archive, destination):
    with zipfile.ZipFile(archive) as source:
        for entry in source.infolist():
            relative = Path(entry.filename.lower())
            if relative.is_absolute() or '..' in relative.parts or '\\' in entry.filename:
                raise RuntimeError('Percorso non sicuro nello ZIP del codec ETSI')
            if not relative.parts or relative.parts[0] not in ('c-code', 'amr-code'):
                continue
            target = destination / relative
            if entry.is_dir():
                target.mkdir(parents=True, exist_ok=True)
            else:
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(source.read(entry).replace(b'\r\n', b'\n'))


def prepare_codec(archive):
    patches = ROOT / 'third_party/tetra-demod/src/decoder/etsi_codec-patches'
    patch_names = [name for name in (patches / 'series').read_text().splitlines() if name.strip()]
    patch_bytes = [(patches / name).read_bytes().replace(b'\r\n', b'\n') for name in patch_names]
    identity = {'archive_sha256': CODEC_SHA256,
                'patches_sha256': hashlib.sha256(b''.join(patch_bytes)).hexdigest()}
    codec = DEPS / 'codec'
    marker = DEPS / 'codec-ready.json'
    try:
        cached = json.loads(marker.read_text())
        if cached['identity'] == identity and cached['files'] and all(
                (codec / name).is_file() and sha256(codec / name) == digest
                for name, digest in cached['files'].items()):
            print('Codec ETSI: sorgenti già pronti', flush=True)
            return codec
    except (OSError, ValueError, KeyError, TypeError):
        pass

    with tempfile.TemporaryDirectory(prefix='codec-', dir=DEPS) as staging:
        target = Path(staging)
        extract_codec(archive, target)
        for patch in patch_bytes:
            run('patch', '--batch', '-p1', '-d', str(target), input=patch)
        for name in CODEC_FILES:
            if not (target / 'c-code' / f'{name}.c').is_file():
                raise RuntimeError(f'Sorgente codec ETSI mancante: {name}.c')
        # Publish only a complete, successfully patched codec.
        if codec.exists():
            shutil.rmtree(codec)
        target.rename(codec)
    files = {str(path.relative_to(codec)): sha256(path)
             for path in sorted(codec.rglob('*')) if path.is_file()}
    marker.write_text(json.dumps({'identity': identity, 'files': files}, indent=2) + '\n')
    return codec


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--codec-archive', type=Path,
                        default=os.environ.get('RTL_TETRA_CODEC_ARCHIVE'),
                        help='ZIP ETSI locale; evita il download (anche RTL_TETRA_CODEC_ARCHIVE)')
    args = parser.parse_args()
    verify_sources()
    archive = ensure_archive(args.codec_archive)
    codec = prepare_codec(archive)
    run('cmake', '-S', str(ROOT / 'tetra'), '-B', str(ROOT / 'build' / 'tetra'),
        f'-DCODEC={codec}')
    run('cmake', '--build', str(ROOT / 'build' / 'tetra'), '--parallel', '4')
    run('ctest', '--test-dir', str(ROOT / 'build' / 'tetra'), '--output-on-failure')
    print('TETRA pronto: seleziona TETRA nel protocollo Live.')


if __name__ == '__main__':
    main()
