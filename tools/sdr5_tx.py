#!/usr/bin/env python3
"""Toggle the device's CW test carrier (SDR5_CMD_TXCW = 0x0B).

Usage: sdr5_tx.py PORT ON|OFF [FREQ_MHZ] [BACKOFF]

FREQ_MHZ is sent first with SET_FREQ when given, so the carrier lands on that
centre (the TX path follows the tuned LO - measured). BACKOFF is the vendor
attenuation in 0.25 dB units, higher = quieter: firmware defaults to 88. Measured
on air, 88 reads 4.9 dB quieter than 76 (so at least half the power); the absolute
dBm figures from the vendor convention (~-3 dBm at 88, ~0 dBm at 76) are still
unanchored - only a conducted measurement through an attenuator can give those.
0 means "keep whatever level the device has".

Test practice: set the frequency and turn TX on here, then receive on the OTHER
board (TX and RX share the modem SRAM bank, so the transmitting board freezes its
own capture). Keying settles in about 1 s; confirm a stop by measuring the other
board, not by trusting the call. Prefer conducted coupling - coax plus a 30-60 dB
attenuator. The transmitter does not emit everywhere the receiver tunes: measured
emission covers roughly 2140..2716 MHz and the 5 GHz region (5000 MHz proven);
1.8 GHz and 3.3 GHz are silent.
"""
import sys, time, zlib, serial

CMD_SET_FREQ = 0x01
CMD_TXCW = 0x0B


def cmd(s, cid, args=b""):
    body = bytes([cid, len(args)]) + args
    s.write(b"S5C1" + body + (zlib.crc32(body) & 0xFFFFFFFF).to_bytes(4, "little"))
    s.flush()


def main():
    port = sys.argv[1]
    on = sys.argv[2].upper() in ("1", "ON", "Y", "YES")
    freq = int(sys.argv[3]) if len(sys.argv) > 3 else None
    backoff = int(sys.argv[4]) if len(sys.argv) > 4 else 0

    s = serial.Serial(port, 115200, timeout=0.2)
    # DTR low / RTS pulse: reset without entering the bootloader, app keeps running.
    s.dtr = False; s.rts = True; time.sleep(0.1); s.rts = False
    time.sleep(1.5); s.reset_input_buffer()

    if freq is not None:
        cmd(s, CMD_SET_FREQ, freq.to_bytes(4, "little"))
        time.sleep(0.8)          # let the app retune and settle before keying
    cmd(s, CMD_TXCW, bytes([1 if on else 0, backoff]))
    time.sleep(0.4)
    print(f"TX CW {'ON' if on else 'OFF'}"
          + (f" at {freq} MHz" if freq is not None else " at the currently tuned MHz")
          + (f" (attenuation {backoff} units = {backoff * 0.25:.1f} dB below max)" if backoff else ""))
    s.close()


if __name__ == "__main__":
    main()
