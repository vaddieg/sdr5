#!/usr/bin/env python3
"""Key the device's test transmitter (SDR5_CMD_TXCW = 0x0B, SDR5_CMD_TXIQ = 0x0C).

Usage:
    sdr5_tx.py PORT CW ON|OFF [FREQ_MHZ] [BACKOFF]
    sdr5_tx.py PORT IQ ON|OFF [FREQ_MHZ] [KIND] [KHZ] [AMP] [Q]

CW keys the vendor tone generator. BACKOFF is the vendor attenuation in 0.25 dB
units (higher = quieter, 0 = keep the current level); firmware defaults to 88,
which measured 4.9 dB quieter than 76 (at least half the power). The absolute dBm
figures of the vendor convention (~-3 dBm at 88) remain unanchored - only a
conducted measurement through an attenuator gives those.

IQ runs the CPU-paced I/Q emitter at 3 MS/s, where the word amplitude is the power
control because the DAC sits at full scale. Measured ladder (receiving board, gain
50): 60 LSB = -45.4 dBFS (same level as the CW tone at 88 units), 15 LSB = -58.5
dBFS, below ~4 LSB the tone is indistinguishable from the floor, and 250 LSB =
-4.3 dBFS - at the top of the receiver's scale, so keep amplitudes small.
KIND: 0 = two-tone comb (+500 kHz and +1200 kHz, firmware amplitudes),
1 = single analytic tone at KHZ with amplitude AMP, 2 = constant word (I = AMP,
Q = Q). Omitted numbers keep firmware defaults.

Test practice: set the frequency and turn TX on here, then receive on the OTHER
board (TX and RX share the modem SRAM bank, so the transmitting board freezes its
own capture). Keying settles in about 1 s. Prefer conducted coupling - coax plus a
30-60 dB attenuator. The transmitter does not emit everywhere the receiver tunes:
measured emission covers roughly 2140..2716 MHz and the 5 GHz region (5000 MHz
proven); 1.8 GHz and 3.3 GHz are silent. Receive about 2 MHz off-centre, since a
carrier exactly at the receiver's centre is erased by its DC removal.
"""
import sys, time, zlib, serial

CMD_SET_FREQ = 0x01
CMD_TXCW = 0x0B
CMD_TXIQ = 0x0C


def cmd(s, cid, args=b""):
    body = bytes([cid, len(args)]) + args
    s.write(b"S5C1" + body + (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "little"))
    s.flush()


def u8(v):
    return max(0, min(255, int(v)))


def main():
    port = sys.argv[1]
    mode = sys.argv[2].upper()
    if mode in ("CW", "IQ"):
        kind_mode = mode
        on = sys.argv[3].upper() in ("1", "ON", "Y", "YES")
        rest = sys.argv[4:]
    else:                                   # legacy form: PORT ON|OFF [FREQ] [BACKOFF]
        kind_mode = "CW"
        on = mode in ("1", "ON", "Y", "YES")
        rest = sys.argv[2:]

    freq = int(rest[0]) if len(rest) > 0 and rest[0] != "" else None
    a1 = int(rest[1]) if len(rest) > 1 else 0      # backoff (CW) / kind (IQ)
    a2 = int(rest[2]) if len(rest) > 2 else 0      # khz (IQ)
    a3 = int(rest[3]) if len(rest) > 3 else 0      # amplitude
    a4 = int(rest[4]) if len(rest) > 4 else 0      # Q (constant word, signed)

    s = serial.Serial(port, 115200, timeout=0.2)
    # DTR low / RTS pulse: reset without entering the bootloader, app keeps running.
    s.dtr = False; s.rts = True; time.sleep(0.1); s.rts = False
    time.sleep(1.5); s.reset_input_buffer()

    if freq is not None:
        cmd(s, CMD_SET_FREQ, freq.to_bytes(4, "little"))
        time.sleep(0.8)          # let the app retune and settle before keying
    if kind_mode == "CW":
        cmd(s, CMD_TXCW, bytes([1 if on else 0, u8(a1)]))
        extra = f" (attenuation {a1} units = {a1 * 0.25:.1f} dB below max)" if a1 else ""
    else:
        cmd(s, CMD_TXIQ, bytes([1 if on else 0, u8(a1), u8(a2 & 0xFF), u8(a2 >> 8), u8(a3), u8(a4)]))
        extra = f" (kind {a1}, {a2} kHz, amp {a3})" if on and a1 else ""
    time.sleep(0.4)
    print(f"TX {kind_mode} {'ON' if on else 'OFF'}"
          + (f" at {freq} MHz" if freq is not None else " at the currently tuned MHz")
          + extra)
    s.close()


if __name__ == "__main__":
    main()
