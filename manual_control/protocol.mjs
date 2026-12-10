export const KEY = { KeyW: 1, KeyS: 2, KeyA: 4, KeyD: 8 };
export const PERIOD_MS = 40;
export const TIMEOUT_MS = 250;

function crc16(bytes, start, end) {
  let crc = 0xffff;
  for (let index = start; index < end; index += 1) {
    crc ^= bytes[index] << 8;
    for (let bit = 0; bit < 8; bit += 1) {
      crc = ((crc << 1) ^ (crc & 0x8000 ? 0x1021 : 0)) & 0xffff;
    }
  }
  return crc;
}

export function encodeControl(sequence, keys, speedCode, frame, pitch) {
  const bytes = Uint8Array.of(0xaa, 0x55, 2, 0x30, sequence, 4, keys, speedCode, frame, pitch, 0, 0, 0x0d, 0x0a);
  const crc = crc16(bytes, 2, 10);
  bytes[10] = crc & 0xff;
  bytes[11] = crc >> 8;
  return bytes;
}

export class StatusParser {
  constructor() {
    this.pending = [];
  }

  push(chunk, onStatus) {
    const bytes = this.pending.concat(Array.from(chunk));
    let start = 0;
    while (start < bytes.length) {
      if (bytes[start] !== 0xaa || (start + 1 < bytes.length && bytes[start + 1] !== 0x55)) {
        start += 1;
        continue;
      }
      if (bytes.length - start < 6) break;
      if (bytes[start + 2] !== 2 || bytes[start + 3] !== 0x31 || bytes[start + 5] !== 3) {
        start += 1;
        continue;
      }
      if (bytes.length - start < 13) break;

      const ready = bytes[start + 6];
      const frameAngle = bytes[start + 7];
      const pitchAngle = bytes[start + 8];
      const expected = bytes[start + 9] | bytes[start + 10] << 8;
      if (ready > 1 || frameAngle > 180 || pitchAngle > 180 ||
          expected !== crc16(bytes, start + 2, start + 9) ||
          bytes[start + 11] !== 0x0d || bytes[start + 12] !== 0x0a) {
        start += 1;
        continue;
      }
      onStatus({ sequence: bytes[start + 4], ready: ready === 1, frameAngle, pitchAngle });
      start += 13;
    }
    this.pending = bytes.slice(start);
  }
}
