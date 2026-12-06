#!/usr/bin/env python
"""Speech-to-text bridge: ESP32 microphone -> PC (Whisper) -> ESP32 OLED.

The ESP32 streams 16 kHz mono 16-bit audio over the USB serial port.
This script detects speech, turns it into text with faster-whisper and
sends the text (ASCII, upper case, no accents) back for the OLED.

Frame format (both directions):  A5 5A <type> <len_lo> <len_hi> <payload>
    'A' ESP32 -> PC : PCM audio
    'T' PC -> ESP32 : text for the screen
    'S' PC -> ESP32 : short status text (line 2)

Close any serial monitor first: only one program can open the COM port.

Examples
    python stt_bridge.py --port COM9                run the bridge
    python stt_bridge.py --port COM9 --check        test the audio stream
    python stt_bridge.py --port COM9 --text "XIN CHAO"   test the screen
"""

import argparse
import queue
import re
import struct
import sys
import threading
import time
import unicodedata
import wave

import numpy as np
import serial

# Vietnamese text must not crash printing when the output is redirected
for _stream in (sys.stdout, sys.stderr):
    try:
        _stream.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

SYNC = b"\xA5\x5A"
RATE = 16000
VERBOSE = False


def debug(*args):
    """Technical details, only printed with --verbose."""
    if VERBOSE:
        print(*args)
FRAME_SAMPLES = 512                      # samples per audio frame (32 ms)
FRAME_SECONDS = FRAME_SAMPLES / RATE


# ---------------------------------------------------------------- protocol
def send_frame(ser, kind, text):
    data = text.encode("ascii", "ignore")[:250]
    ser.write(SYNC + kind + struct.pack("<H", len(data)) + data)


def to_screen_text(text):
    """Vietnamese text -> upper case ASCII that the OLED font can draw."""
    text = text.replace("đ", "d").replace("Đ", "D")
    text = unicodedata.normalize("NFD", text)
    text = "".join(c for c in text if unicodedata.category(c) != "Mn")
    text = text.upper()
    text = re.sub(r"[^A-Z0-9 .,:?!\-]", " ", text)
    return re.sub(r"\s+", " ", text).strip()


class FrameReader:
    """Pulls audio frames out of the serial byte stream (resyncs on noise)."""

    def __init__(self, ser):
        self.ser = ser
        self.buf = bytearray()

    def frames(self):
        while True:
            chunk = self.ser.read(self.ser.in_waiting or 1)
            if chunk:
                self.buf += chunk

            while True:
                i = self.buf.find(SYNC)
                if i < 0:
                    del self.buf[:-1]          # keep a possible half sync
                    break
                if len(self.buf) < i + 5:
                    del self.buf[:i]
                    break
                kind = self.buf[i + 2:i + 3]
                length = self.buf[i + 3] | (self.buf[i + 4] << 8)
                if length > 4096:              # corrupted header, skip it
                    del self.buf[:i + 2]
                    continue
                if len(self.buf) < i + 5 + length:
                    del self.buf[:i]
                    break
                payload = bytes(self.buf[i + 5:i + 5 + length])
                del self.buf[:i + 5 + length]
                if kind == b"A":
                    yield np.frombuffer(payload, dtype="<i2")


# ------------------------------------------------------------------- modes
def open_port(name, baud):
    ser = serial.Serial()
    ser.port = name
    ser.baudrate = baud
    ser.timeout = 0.1
    ser.dtr = False        # do not reset the board when the port opens
    ser.rts = False
    ser.open()
    return ser


def run_check(ser, seconds, wav_path):
    print(f"Reading audio for {seconds} s ... speak or clap near the mic")
    reader = FrameReader(ser)
    start = time.time()
    chunks = []
    for samples in reader.frames():
        chunks.append(samples)
        if time.time() - start > seconds:
            break
    if not chunks:
        print("NO AUDIO RECEIVED. Is the ESP32 running the STT firmware and "
              "is the serial monitor closed?")
        return 1
    audio = np.concatenate(chunks)
    rms = [float(np.sqrt(np.mean(c.astype(np.float64) ** 2))) for c in chunks]
    print(f"frames={len(chunks)}  seconds={len(audio) / RATE:.1f}  "
          f"rms min={min(rms):.0f} median={np.median(rms):.0f} "
          f"max={max(rms):.0f}  peak={int(np.abs(audio).max())}")
    if wav_path:
        with wave.open(wav_path, "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(RATE)
            w.writeframes(audio.tobytes())
        print("saved", wav_path)
    return 0


def run_bridge(ser, model_name, language, save_dir):
    from faster_whisper import WhisperModel

    print(f"Loading Whisper model '{model_name}' (first run downloads it)...")
    model = WhisperModel(model_name, device="cpu", compute_type="int8")
    print("Model ready. Speak into the microphone. Ctrl+C to stop.")

    jobs = queue.Queue()

    def worker():
        while True:
            audio = jobs.get()
            try:
                transcribe_job(audio)
            except Exception as error:          # keep the thread alive
                print("transcribe error:", repr(error))
                send_frame(ser, b"S", "LOI")

    count = 0

    def transcribe_job(audio):
        nonlocal count
        if True:
            send_frame(ser, b"S", "XU LY...")
            count += 1
            if save_dir:
                with wave.open(f"{save_dir}/speech_{count:03d}.wav", "wb") as w:
                    w.setnchannels(1)
                    w.setsampwidth(2)
                    w.setframerate(RATE)
                    w.writeframes(audio.tobytes())
            peak = float(np.abs(audio).max()) or 1.0
            samples = audio.astype(np.float32) / peak * 0.9
            t0 = time.time()
            segments, _ = model.transcribe(
                samples, language=language, beam_size=1,
                condition_on_previous_text=False, vad_filter=False)
            parts = []
            for seg in segments:
                if seg.no_speech_prob > 0.7 or seg.avg_logprob < -1.5:
                    continue
                parts.append(seg.text.strip())
            text = " ".join(parts).strip()
            if text:
                print(f"Ban noi: {text}")
            debug(f"  (nhan dang mat {time.time() - t0:.1f}s)")
            screen = to_screen_text(text)
            if screen:
                debug("      screen:", screen)
                send_frame(ser, b"T", screen)
            send_frame(ser, b"S", "SAN SANG")

    threading.Thread(target=worker, daemon=True).start()
    send_frame(ser, b"S", "SAN SANG")

    reader = FrameReader(ser)
    noise = 400.0                      # running estimate of the background
    preroll = []                       # frames just before speech starts
    speech = []                        # frames of the current sentence
    silence = 0
    last_report = time.time()

    for samples in reader.frames():
        rms = float(np.sqrt(np.mean(samples.astype(np.float64) ** 2)))

        # Background level: follows quiet moments quickly and rises slowly
        # (it never rises while somebody is speaking)
        if rms < noise:
            noise = 0.8 * noise + 0.2 * rms
        elif not speech:
            noise *= 1.003
        noise = max(noise, 80.0)

        start_level = noise * 2.5 + 200.0
        stop_level = noise * 1.8 + 100.0

        if time.time() - last_report > 3:
            last_report = time.time()
            debug(f"level rms={rms:.0f} background={noise:.0f} "
                  f"start>{start_level:.0f} stop<{stop_level:.0f}")

        if not speech:
            if rms > start_level:
                speech = preroll[-8:] + [samples]
                silence = 0
                send_frame(ser, b"S", "DANG NGHE")
                debug(f"speech start (rms {rms:.0f}, level {start_level:.0f})")
            else:
                preroll.append(samples)
                preroll = preroll[-10:]
        else:
            speech.append(samples)
            silence = silence + 1 if rms < stop_level else 0
            too_long = len(speech) * FRAME_SECONDS > 15
            if silence * FRAME_SECONDS > 0.9 or too_long:
                audio = np.concatenate(speech)
                duration = len(audio) / RATE
                speech = []
                preroll = []
                if duration > 0.5:
                    debug(f"speech end: {duration:.1f} s")
                    jobs.put(audio)
                else:
                    send_frame(ser, b"S", "SAN SANG")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--port", default="COM9")
    ap.add_argument("--baud", type=int, default=2000000)   # same as the firmware
    ap.add_argument("--model", default="small",
                    help="tiny, base, small (default), medium")
    ap.add_argument("--language", default="vi")
    ap.add_argument("--check", action="store_true",
                    help="only record a few seconds and print audio levels")
    ap.add_argument("--seconds", type=float, default=5)
    ap.add_argument("--wav", help="with --check: save the audio to this file")
    ap.add_argument("--text", help="send this text to the screen and exit")
    ap.add_argument("--save-dir", help="save every sentence as a wav file")
    ap.add_argument("--verbose", action="store_true",
                    help="also print technical details (levels, timings)")
    args = ap.parse_args()
    globals()["VERBOSE"] = args.verbose

    ser = open_port(args.port, args.baud)
    try:
        if args.text:
            send_frame(ser, b"S", "THU NGHIEM")
            send_frame(ser, b"T", to_screen_text(args.text))
            time.sleep(0.3)
            print("sent:", to_screen_text(args.text))
            return 0
        if args.check:
            return run_check(ser, args.seconds, args.wav)
        run_bridge(ser, args.model, args.language, args.save_dir)
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
