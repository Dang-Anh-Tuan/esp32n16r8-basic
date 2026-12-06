#!/usr/bin/env python
"""Voice controlled music player for the ESP32.

Idle:  say "mở bài <tên bài>" into the ESP32 microphone.
  1. Whisper turns your voice into text (on this PC).
  2. The song is found on YouTube (only its title / channel are read).
  3. It is opened in a browser window on this PC (as a YouTube Mix, so
     "next song" works) and the PC speakers are muted.
  4. The sound the PC plays is captured (loopback) and streamed over the USB
     serial port to the ESP32, which plays it on its speaker.
  5. The OLED shows the title, the artist and the waveform.

While music plays, press the BOOT button once: the music pauses and the
board listens for a command for about 10 seconds:
    "dừng" / "tắt"            stop
    "tiếp tục"                 resume
    "bài tiếp" / "bài khác"    next song
    "mở bài <tên bài>"         play another song
If nothing is said the music simply continues.

Frames (both directions): A5 5A <type> <len_lo> <len_hi> <payload>
  ESP32 -> PC : 'A' microphone audio, 'B' BOOT button, 'D' status report
  PC -> ESP32 : 'T' screen text, 'S' status, 'M' "TITLE\\nARTIST",
                'P' music audio (16 kHz mono 16-bit), 'X' flush / stop

Close any serial monitor first: only one program can use the COM port.

Examples
    python music_bridge.py --login                 sign in to YouTube once
    python music_bridge.py --port COM9             voice control
    python music_bridge.py --port COM9 --play "Noi nay co anh Son Tung"
"""

import argparse
import atexit
import json
import os
import queue
import re
import struct
import subprocess
import sys
import threading
import time
import urllib.request
import warnings

import numpy as np
import serial

warnings.filterwarnings("ignore", message="data discontinuity")

try:
    # must be imported before soundcard (both set up Windows COM)
    from pycaw.pycaw import AudioUtilities
except Exception:                       # volume control is optional
    AudioUtilities = None

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from stt_bridge import FRAME_SAMPLES, FRAME_SECONDS, RATE, SYNC, open_port, to_screen_text  # noqa: E402

BROWSERS = [
    r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
    r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
    r"C:\Program Files\Google\Chrome\Application\chrome.exe",
    r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
]
# The browser profile is kept here, so a YouTube login (e.g. Premium)
# made once with --login is remembered
PROFILE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "music_browser_profile")
DEBUG_PORT = 9229          # browser remote-debugging port (this PC only)
READY = "SAN SANG"
LISTEN_SECONDS = 10        # how long the board listens after BOOT is pressed
LISTEN_PROMPT = "NOI: TAM DUNG, DUNG, TIEP TUC, BAI TIEP HOAC MO BAI <TEN>"
PAUSE_PROMPT = "DANG TAM DUNG. NOI: TIEP TUC, DUNG HOAC BAI TIEP"

# Runs inside the YouTube page: presses "Skip ad" and reads the song info
PAGE_SCRIPT = """(() => {
  const skip = document.querySelector(
    '.ytp-skip-ad-button, .ytp-ad-skip-button, '
    + '.ytp-ad-skip-button-modern, .ytp-ad-skip-button-container button');
  if (skip) { skip.click(); }
  const video = document.querySelector('video');
  const title = document.querySelector(
    'h1.ytd-watch-metadata yt-formatted-string, h1.ytd-watch-metadata');
  const channel = document.querySelector(
    '#owner ytd-channel-name a, ytd-channel-name a');
  return JSON.stringify({
    skipped: !!skip,
    ad: !!document.querySelector('.ad-showing'),
    title: title ? title.innerText : '',
    channel: channel ? channel.innerText : '',
    paused: video ? video.paused : false});
})()"""
PAUSE_SCRIPT = "(() => { const v = document.querySelector('video'); if (v) v.pause(); })()"
PLAY_SCRIPT = "(() => { const v = document.querySelector('video'); if (v) v.play(); })()"
NEXT_SCRIPT = ("(() => { const b = document.querySelector('.ytp-next-button');"
               " if (b) { b.click(); return 'ok'; } return ''; })()")


# ------------------------------------------------------------------- link
class Link:
    """Serial connection to the ESP32 (safe to use from several threads)."""

    def __init__(self, ser):
        self.ser = ser
        self.lock = threading.Lock()

    def send(self, kind, payload=b""):
        if isinstance(payload, str):
            payload = payload.encode("ascii", "ignore")
        payload = payload[:2000]
        with self.lock:
            self.ser.write(SYNC + kind + struct.pack("<H", len(payload)) + payload)

    def text(self, text):
        self.send(b"T", to_screen_text(text)[:200])

    def status(self, text):
        self.send(b"S", text[:15])


def packets(ser):
    """Yield (kind, payload) for every frame coming from the ESP32."""
    buf = bytearray()
    while True:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf += chunk
        while True:
            i = buf.find(SYNC)
            if i < 0:
                del buf[:-1]
                break
            if len(buf) < i + 5:
                del buf[:i]
                break
            kind = bytes(buf[i + 2:i + 3])
            length = buf[i + 3] | (buf[i + 4] << 8)
            if length > 4096:
                del buf[:i + 2]
                continue
            if len(buf) < i + 5 + length:
                del buf[:i]
                break
            payload = bytes(buf[i + 5:i + 5 + length])
            del buf[:i + 5 + length]
            yield kind, payload


# -------------------------------------------------------- voice commands
PLAY_COMMAND = re.compile(
    r"\b(?:mở|bật|phát|cho nghe|nghe)\b[\s,]*"
    r"(?:(?:cho|giúp|giùm)\s+(?:tôi|mình|em|anh)\b[\s,]*)?"
    r"(?:(?:bài hát|bài|ca khúc)\b[\s,]*)?"
    r"(.+)$")
NEXT_WORDS = ("bài tiếp", "bài khác", "bài sau", "chuyển bài", "qua bài",
              "sang bài", "next", "bỏ qua")
RESUME_WORDS = ("tiếp tục", "phát tiếp", "chơi tiếp", "nghe tiếp", "mở tiếp")
PAUSE_WORDS = ("tạm dừng", "tạm ngưng", "tạm nghỉ", "dừng một chút",
               "dừng chút", "pause")
STOP_WORDS = ("dừng", "tắt", "thôi", "ngừng", "kết thúc", "stop")


def parse_command(text):
    """'Mở cho tôi bài Nơi này có anh.' -> 'nơi này có anh' (or None)."""
    match = PLAY_COMMAND.search(text.lower().strip(" .,!?"))
    if not match:
        return None
    return match.group(1).strip(" .,!?") or None


def classify(text):
    """Command while music is playing -> (action, argument)."""
    lowered = text.lower()
    if any(word in lowered for word in NEXT_WORDS):
        return "next", None
    if any(word in lowered for word in RESUME_WORDS):
        return "resume", None
    if any(word in lowered for word in PAUSE_WORDS):
        return "pause", None
    query = parse_command(text)
    if query:
        return "play", query
    if any(word in lowered for word in STOP_WORDS):
        return "stop", None
    return None, None


# ---------------------------------------------------------------- YouTube
def search_youtube(query):
    """Find the first matching video (reads title / channel only)."""
    import yt_dlp

    options = {"quiet": True, "no_warnings": True,
               "skip_download": True, "extract_flat": True}
    with yt_dlp.YoutubeDL(options) as ydl:
        info = ydl.extract_info(f"ytsearch1:{query}", download=False)
    entries = info.get("entries") or []
    if not entries:
        return None
    entry = entries[0]
    video_id = entry["id"]
    return {
        # "RD<id>" = YouTube Mix, which gives a working "next song"
        "url": f"https://www.youtube.com/watch?v={video_id}&list=RD{video_id}",
        "title": entry.get("title") or query,
        "channel": entry.get("channel") or entry.get("uploader") or "",
        "duration": entry.get("duration") or 0,
    }


def short_title(title):
    """'NƠI NÀY CÓ ANH | OFFICIAL MUSIC VIDEO | ...' -> 'NOI NAY CO ANH'"""
    title = title.split("|")[0]
    title = re.sub(r"[\(\[\{].*?[\)\]\}]", " ", title)
    return to_screen_text(title)[:21].strip()


def short_artist(channel):
    """'Sơn Tùng M-TP Official' -> 'SON TUNG M-TP'"""
    text = to_screen_text(channel)
    text = re.sub(r"\b(OFFICIAL|VEVO|TOPIC)\b", " ", text)
    return re.sub(r"\s+", " ", text).strip()[:15]


def find_browser():
    for path in BROWSERS:
        if os.path.exists(path):
            return path
    raise RuntimeError("Edge or Chrome was not found")


def open_browser(url):
    # A separate profile lets the autoplay flag work even if the browser
    # is already open, and lets us close exactly this window afterwards.
    return subprocess.Popen([
        find_browser(),
        f"--user-data-dir={PROFILE_DIR}",
        "--autoplay-policy=no-user-gesture-required",
        f"--remote-debugging-port={DEBUG_PORT}",   # skip ads, pause, next
        "--remote-allow-origins=*",
        "--no-first-run", "--no-default-browser-check",
        "--new-window", url,
    ])


def close_browser(process):
    if process is not None:
        subprocess.run(["taskkill", "/PID", str(process.pid), "/T", "/F"],
                       capture_output=True)
    ps = ("Get-CimInstance Win32_Process | Where-Object "
          "{ $_.CommandLine -like '*music_browser_profile*' } | "
          "ForEach-Object { Stop-Process -Id $_.ProcessId -Force }")
    subprocess.run(["powershell", "-NoProfile", "-Command", ps],
                   capture_output=True)


class BrowserControl:
    """Runs small scripts inside the YouTube tab (Chrome DevTools protocol)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.connection = None

    def _connect(self):
        import websocket
        url = f"http://127.0.0.1:{DEBUG_PORT}/json"
        tabs = json.load(urllib.request.urlopen(url, timeout=2))
        page = next(t for t in tabs if t.get("type") == "page"
                    and "youtube.com" in t.get("url", ""))
        self.connection = websocket.create_connection(
            page["webSocketDebuggerUrl"], timeout=3)

    def _drop(self):
        if self.connection is not None:
            try:
                self.connection.close()
            except Exception:
                pass
        self.connection = None

    def evaluate(self, expression):
        with self.lock:
            for _ in range(2):
                try:
                    if self.connection is None:
                        self._connect()
                    self.connection.send(json.dumps({
                        "id": 1, "method": "Runtime.evaluate",
                        "params": {"expression": expression,
                                   "returnByValue": True}}))
                    while True:
                        reply = json.loads(self.connection.recv())
                        if reply.get("id") == 1:
                            return (reply.get("result", {})
                                    .get("result", {}).get("value"))
                except Exception:
                    self._drop()
            return None

    def close(self):
        with self.lock:
            self._drop()


class PageWatcher(threading.Thread):
    """Skips ads and reports when the song in the page changes."""

    def __init__(self, control, on_song, keep_playing=lambda: True):
        super().__init__(daemon=True)
        self.control = control
        self.on_song = on_song
        self.keep_playing = keep_playing
        self.stop_event = threading.Event()
        self.title = None
        self.ad_reported = False

    def run(self):
        while not self.stop_event.is_set():
            raw = self.control.evaluate(PAGE_SCRIPT)
            try:
                info = json.loads(raw) if raw else None
            except ValueError:
                info = None
            if info:
                self._handle(info)
            self.stop_event.wait(1.0)

    def _handle(self, info):
        # The page sometimes waits for a click: start the video ourselves
        if info.get("paused") and not info["ad"] and self.keep_playing():
            self.control.evaluate(PLAY_SCRIPT)
            print("Video dang dung, tu bam phat")
        if info["skipped"]:
            print("Da bam 'Bo qua quang cao'")
        elif info["ad"]:
            if not self.ad_reported:
                print("Dang co quang cao (khong the bo qua)...")
            self.ad_reported = True
        else:
            self.ad_reported = False
        title = info["title"].strip()
        channel = (info["channel"].strip().splitlines() or [""])[0]
        # The channel name is loaded a little later than the title, so
        # report again when it appears
        if title and not info["ad"] and (title, channel) != self.title:
            self.title = (title, channel)
            self.on_song(title, channel)


# ------------------------------------------------- system audio capture
class LoopbackCapture(threading.Thread):
    """Records what the PC plays and converts it to 16 kHz mono 16-bit."""

    def __init__(self):
        super().__init__(daemon=True)
        self.lock = threading.Lock()
        self.ring = np.zeros(0, dtype=np.int16)
        self.stop_event = threading.Event()
        self.last_data = time.time()
        self.error = None

    def run(self):
        try:
            import ctypes

            import soundcard as sc

            # soundcard sets COM up only for the thread that first imports
            # it, so every later capture thread has to do it itself (the 2nd
            # song failed with error 0x800401f0 before). It must come after
            # the import, which does its own setup.
            ctypes.windll.ole32.CoInitializeEx(None, 0)
            from scipy.signal import firwin, lfilter

            # soundcard turns these warnings on again when it is imported
            warnings.filterwarnings("ignore", message="data discontinuity")

            speaker = sc.default_speaker()
            mic = sc.get_microphone(id=str(speaker.name),
                                    include_loopback=True)
            taps = firwin(63, 7000, fs=48000)
            state = np.zeros(len(taps) - 1)
            with mic.recorder(samplerate=48000, channels=2) as recorder:
                while not self.stop_event.is_set():
                    data = recorder.record(numframes=2400)       # 50 ms
                    mono = data.mean(axis=1)
                    filtered, state = lfilter(taps, 1.0, mono, zi=state)
                    out = np.clip(filtered[::3] * 32767, -32768, 32767)
                    with self.lock:
                        self.ring = np.concatenate(
                            [self.ring, out.astype(np.int16)])[-RATE:]
                        self.last_data = time.time()
        except Exception as error:      # reported by the player
            self.error = error

    def take(self, count):
        with self.lock:
            if len(self.ring) < count:
                return None
            chunk, self.ring = self.ring[:count], self.ring[count:]
            return chunk


class PcMute:
    """Mutes the PC speakers while the song plays on the ESP32.

    Windows loopback recording is not affected by mute or volume, so the
    sound is still captured and streamed. The old state is always restored.
    """

    def __init__(self, enabled):
        self.enabled = enabled and AudioUtilities is not None
        self.volume = None
        self.was_muted = 0

    def on(self):
        if not self.enabled:
            return
        try:
            import comtypes
            comtypes.CoInitialize()
            self.volume = AudioUtilities.GetSpeakers().EndpointVolume
            self.was_muted = self.volume.GetMute()
            self.volume.SetMute(1, None)
            atexit.register(self.off)       # restore even on a crash / Ctrl+C
            print("Da tat tieng may tinh (se bat lai khi xong)")
        except Exception as error:
            print("Khong tat duoc tieng may tinh:", repr(error))
            self.volume = None

    def off(self):
        if self.volume is None:
            return
        try:
            self.volume.SetMute(self.was_muted, None)
            print("Da bat lai tieng may tinh")
        except Exception as error:
            print("Khong bat lai duoc tieng, hay bat thu cong:", repr(error))
        self.volume = None


def describe_report(payload):
    """The ESP32 reports what it received and played, once per second."""
    if len(payload) < 12:
        return ""
    received, dropped, played = struct.unpack("<3I", payload[:12])
    return (f"ESP32: nhan {received // 1024} KB, "
            f"bo {dropped // 1024} KB, phat {played // 1024} KB")


# -------------------------------------------------------------- playback
class Player:
    """Plays one song session at a time and streams it to the ESP32."""

    def __init__(self, link, mute=True):
        self.link = link
        self.mute = mute
        self.stop_event = threading.Event()
        self.thread = None
        self.playing = False
        self.listening = False
        self.paused = False              # paused until "tiếp tục"
        self.listen_deadline = 0.0
        self.control = None
        self.title = ""
        self.artist = ""

    # -- called from other threads ------------------------------------
    def start(self, query, max_seconds=None):
        if self.playing:
            return
        self.playing = True
        self.listening = False
        self.stop_event.clear()
        self.thread = threading.Thread(
            target=self._run, args=(query, max_seconds), daemon=True)
        self.thread.start()

    def stop(self):
        self.stop_event.set()

    def replace(self, query):
        """Stop the current song and play another one."""
        def worker():
            self.stop()
            if self.thread:
                self.thread.join(timeout=15)
            self.start(query)
        threading.Thread(target=worker, daemon=True).start()

    def begin_listening(self):
        if not self.playing or self.listening:
            return
        self.listening = True
        self.listen_deadline = time.time() + LISTEN_SECONDS
        if self.control:
            self.control.evaluate(PAUSE_SCRIPT)
        self.link.send(b"X")                     # empty the ESP32 buffer
        self.link.status("NGHE LENH")
        self.link.text(LISTEN_PROMPT)
        print(f"Tam dung. Hay noi lenh ({LISTEN_SECONDS} giay)...")

    def pause_music(self):
        """Pause and stay paused (the board keeps listening) until resumed."""
        if not self.playing:
            return
        if not self.listening:
            self.begin_listening()
        self.paused = True
        self.listen_deadline = float("inf")
        self.link.status("TAM DUNG")
        self.link.text(PAUSE_PROMPT)
        print("Da tam dung. Noi 'tiep tuc' de phat tiep")

    def resume_music(self):
        if not self.listening:
            return
        self.paused = False
        self.listening = False
        if self.control:
            self.control.evaluate(PLAY_SCRIPT)
        self._show_song()
        print("Phat tiep")

    def next_song(self):
        if self.control and self.control.evaluate(NEXT_SCRIPT) == "ok":
            print("Chuyen bai tiep theo")
        else:
            print("Khong co bai tiep theo trong danh sach")
        self.listening = False
        if self.control:
            self.control.evaluate(PLAY_SCRIPT)
        self._show_song()

    # -- internals ------------------------------------------------------
    def _show_song(self):
        self.link.send(b"M", f"{self.title}\n{self.artist}")

    def _on_song(self, title, channel):
        self.title = short_title(title) or "BAI HAT"
        self.artist = short_artist(channel)
        print(f"Dang phat: {title}  -  {channel}")
        if not self.listening:
            self._show_song()

    def _run(self, query, max_seconds):
        browser = None
        capture = None
        watcher = None
        muter = PcMute(self.mute)
        try:
            self.link.status("TIM BAI...")
            self.link.text("TIM: " + query)
            print(f"Dang tim: {query}")
            song = search_youtube(query)
            if song is None:
                print("Khong tim thay bai nay")
                self.link.text("KHONG TIM THAY BAI NAY")
                return

            self.title = short_title(song["title"]) or "BAI HAT"
            self.artist = short_artist(song["channel"])
            print(f"Phat: {song['title']}  -  {song['channel']}")
            print(f"      {song['url']}")

            capture = LoopbackCapture()
            capture.start()
            self._show_song()
            muter.on()
            browser = open_browser(song["url"])
            atexit.register(close_browser, browser)
            self.control = BrowserControl()
            watcher = PageWatcher(self.control, self._on_song,
                                  keep_playing=lambda: not self.listening)
            watcher.start()
            self._stream(capture, max_seconds)
        except Exception as error:
            print("Loi:", repr(error))
            self.link.text("LOI " + type(error).__name__)
        finally:
            if capture:
                capture.stop_event.set()
            if watcher:
                watcher.stop_event.set()
            if self.control:
                self.control.close()
            close_browser(browser)
            muter.off()
            self.link.send(b"X")
            self.link.status(READY)
            self.link.text("DA DUNG. NOI MO BAI DE NGHE TIEP")
            print("Da dung. San sang.")
            self.control = None
            self.listening = False
            self.paused = False
            self.playing = False

    def _stream(self, capture, max_seconds):
        begin = time.time()
        audio_since = None
        last_loud = time.time()
        last_sent = time.time()
        limit = max_seconds or 4 * 3600
        loud_run = 0                     # consecutive chunks with real sound
        silent = np.zeros(FRAME_SAMPLES, dtype="<i2")

        while not self.stop_event.is_set():
            now = time.time()
            if capture.error:
                raise capture.error
            if now - begin > limit:
                print("Het gio")
                return

            chunk = capture.take(FRAME_SAMPLES)
            if self.listening:
                last_loud = now          # paused: no silence timeout
                time.sleep(0.01)
                continue
            if chunk is None:
                # Only fill with silence if the capture itself went quiet
                if (now - capture.last_data > 0.2
                        and now - last_sent > FRAME_SECONDS):
                    self.link.send(b"P", silent.tobytes())
                    last_sent = now
                time.sleep(0.004)
                continue

            self.link.send(b"P", chunk.astype("<i2").tobytes())
            last_sent = now

            level = np.abs(chunk).max()
            if level > 100:
                last_loud = now
            loud_run = loud_run + 1 if level > 300 else 0
            if loud_run >= 6 and audio_since is None:    # about 0.2 s of sound
                audio_since = now
                print("Dang phat qua loa ESP32 ...")
            elif audio_since and now - last_loud > 25:
                print("Im lang qua lau, dung")
                return
            elif audio_since is None and now - begin > 40:
                print("Khong thay am thanh tu YouTube, dung")
                return


# -------------------------------------------------- speech recognition
def run_play_only(ser, args, link, player):
    link.send(b"X")
    player.start(args.play, args.max_seconds)
    try:
        for kind, payload in packets(ser):
            if kind == b"D" and args.debug:
                print(describe_report(payload))
            if kind == b"B":
                player.stop()
            if not player.playing:
                break
    except KeyboardInterrupt:
        player.stop()
        time.sleep(2)


def run(ser, args):
    from faster_whisper import WhisperModel

    link = Link(ser)
    player = Player(link, mute=not args.no_mute)

    if args.play:
        run_play_only(ser, args, link, player)
        return

    print(f"Loading Whisper model '{args.model}' ...")
    model = WhisperModel(args.model, device="cpu", compute_type="int8")
    print("Ready. Say: 'Mở bài <tên bài>'.  Ctrl+C to quit.")
    link.status(READY)
    link.text("NOI: MO BAI <TEN BAI>")

    jobs = queue.Queue()
    busy = threading.Event()          # a sentence is being recognised

    def handle(text):
        print(f"Ban noi: {text}")
        if player.playing:
            action, argument = classify(text)
            if action == "stop":
                print("Dung nhac")
                player.stop()
            elif action == "resume":
                player.resume_music()
            elif action == "pause":
                player.pause_music()
            elif action == "next":
                player.paused = False
                player.next_song()
            elif action == "play":
                print(f"Doi sang bai: {argument}")
                player.replace(argument)
            elif player.paused:
                print("Khong hieu lenh (van dang tam dung)")
            else:
                print("Khong hieu lenh, phat tiep")
                player.resume_music()
            return
        link.text(text)
        query = parse_command(text)
        if query:
            player.start(query)
        else:
            link.status(READY)

    def worker():
        while True:
            audio = jobs.get()
            try:
                link.status("XU LY...")
                peak = float(np.abs(audio).max()) or 1.0
                samples = audio.astype(np.float32) / peak * 0.9
                segments, _ = model.transcribe(
                    samples, language=args.language, beam_size=1,
                    condition_on_previous_text=False, vad_filter=False)
                text = " ".join(
                    seg.text.strip() for seg in segments
                    if seg.no_speech_prob <= 0.7 and seg.avg_logprob >= -1.5
                ).strip()
                if text:
                    handle(text)
                elif player.playing and not player.paused:
                    print("Khong nghe ro, phat tiep")
                    player.resume_music()
                elif player.playing:
                    print("Khong nghe ro (van dang tam dung)")
                else:
                    link.status(READY)
            except Exception as error:
                print("Loi nhan dang:", repr(error))
                link.status("LOI")
                if not player.paused:
                    player.resume_music()
            finally:
                busy.clear()

    threading.Thread(target=worker, daemon=True).start()

    noise = 400.0
    preroll, speech, silence = [], [], 0
    try:
        for kind, payload in packets(ser):
            if kind == b"D" and args.debug:
                print(describe_report(payload))
            if kind == b"B":
                if player.playing:
                    if player.listening:
                        player.resume_music()
                    else:
                        player.begin_listening()
                continue
            if kind != b"A":
                continue

            # While music plays the microphone only listens after BOOT
            if player.playing and not player.listening:
                speech, preroll, silence = [], [], 0
                continue
            if (player.listening and not speech and not busy.is_set()
                    and time.time() > player.listen_deadline):
                print("Het gio nghe lenh, phat tiep")
                player.resume_music()
                continue

            samples = np.frombuffer(payload, dtype="<i2")
            rms = float(np.sqrt(np.mean(samples.astype(np.float64) ** 2)))
            if rms < noise:
                noise = 0.8 * noise + 0.2 * rms
            elif not speech:
                noise *= 1.003
            noise = max(noise, 80.0)
            start_level = noise * 2.5 + 200.0
            stop_level = noise * 1.8 + 100.0

            if not speech:
                if rms > start_level:
                    speech = preroll[-8:] + [samples]
                    silence = 0
                    if player.listening and not player.paused:
                        player.listen_deadline = time.time() + 15
                    link.status("DANG NGHE")
                else:
                    preroll = (preroll + [samples])[-10:]
            else:
                speech.append(samples)
                silence = silence + 1 if rms < stop_level else 0
                too_long = len(speech) * FRAME_SECONDS > 15
                if silence * FRAME_SECONDS > 0.9 or too_long:
                    audio = np.concatenate(speech)
                    speech, preroll = [], []
                    if len(audio) / RATE > 0.5:
                        busy.set()
                        jobs.put(audio)
                    elif player.listening:
                        link.status("NGHE LENH")
                    else:
                        link.status(READY)
    except KeyboardInterrupt:
        print("\nStopping ...")
        player.stop()
        time.sleep(2)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--port", default="COM9")
    ap.add_argument("--baud", type=int, default=2000000)
    ap.add_argument("--model", default="small")
    ap.add_argument("--language", default="vi")
    ap.add_argument("--play", help="skip the voice step and play this song")
    ap.add_argument("--max-seconds", type=float,
                    help="with --play: stop after this many seconds")
    ap.add_argument("--no-mute", action="store_true",
                    help="do not mute the PC speakers while playing")
    ap.add_argument("--debug", action="store_true",
                    help="print what the ESP32 received and played")
    ap.add_argument("--login", action="store_true",
                    help="open the music browser once so you can sign in to "
                         "YouTube (Premium = no ads); the login is remembered")
    ap.add_argument("--unmute", action="store_true",
                    help="turn the PC sound back on, close the music "
                         "browser window and exit")
    args = ap.parse_args()

    if args.login:
        # Plain browser window (no automation flags) so Google accepts the login
        subprocess.Popen([
            find_browser(), f"--user-data-dir={PROFILE_DIR}",
            "--no-first-run", "--no-default-browser-check",
            "https://accounts.google.com/ServiceLogin?service=youtube"])
        print("Dang nhap tai khoan YouTube Premium trong cua so vua mo.")
        print("Dong cua so bang dau X khi xong, roi nhan Enter o day.")
        input("Nhan Enter ... ")
        close_browser(None)
        print("Da luu. Tu gio nhac se phat bang tai khoan nay (khong quang cao).")
        return 0

    if args.unmute:
        close_browser(None)
        if AudioUtilities is not None:
            import comtypes
            comtypes.CoInitialize()
            volume = AudioUtilities.GetSpeakers().EndpointVolume
            volume.SetMute(0, None)
        print("Tieng may tinh da bat lai.")
        return 0

    ser = open_port(args.port, args.baud)
    try:
        run(ser, args)
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
