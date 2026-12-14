export function tetraSlotLabel(slot, synchronized) {
  if (!synchronized) return 'Sconosciuto';
  if (!slot.active) return 'Controllo / inattivo';
  if (slot.encryption > 0) return 'Cifrato (radio)';
  if (slot.e2ee === 1) return 'Cifrato (E2EE)';
  if (slot.encryption === 0 && slot.e2ee === 0 && slot.speech === 1) return 'Voce in chiaro';
  if (slot.encryption === 0 && slot.speech === 0) return 'Dati in chiaro (radio)';
  if (slot.encryption === 0) return 'Radio in chiaro · servizio da verificare';
  return 'Cifratura sconosciuta';
}

export function tetraEncryptionLabel(value, synchronized) {
  if (!synchronized || !Number.isInteger(value) || value < 0) return 'Sconosciuta';
  return value === 0 ? 'In chiaro (modo 0)' : `Cifrata (modo ${value})`;
}
