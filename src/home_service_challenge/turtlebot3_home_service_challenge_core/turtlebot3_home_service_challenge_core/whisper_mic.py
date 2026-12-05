#!/usr/bin/env python3
"""12주차 — Whisper: 마이크 입력을 실시간으로 텍스트 출력 + /voice_cmd 발행 (파이널 프로젝트).

  conda activate ire_ai
  python3 whisper_mic.py                    # 말하면 텍스트가 찍히고 /voice_cmd 로 발행된다
  python3 whisper_mic.py --model small
  python3 whisper_mic.py --energy 1000      # 임계값 수동 지정 (기본: 자동 계산)

Ctrl+C 로 종료.

동작 방식: SpeechRecognition 이 마이크를 감시하다가 소리 크기가 임계값을 넘으면
녹음을 시작하고, 말이 끊기면 한 덩어리로 큐에 넣는다. 그 덩어리를 Whisper 에 넘긴다.
즉 "말할 때만" 인식하므로 계속 추론을 돌리지 않아도 된다.

임계값은 시작할 때 주변 소음을 2초간 재서 자동으로 정한다. 조용한 방에서는 낮게,
시끄러운 곳에서는 높게 잡힌다. 말해도 반응이 없으면 --energy 로 낮춰 볼 것.

파이널 프로젝트 수정:
  - 인식 결과를 /voice_cmd (std_msgs/String) 로 발행 → llm_cmd.py 가 받는다
  - Whisper 가 조용할 때 지어내는 문장(IGNORE)은 발행하지 않는다
  - (선택) --prompt 로 initial_prompt 를 줄 수 있다 — 기본은 끔
  - temperature 0 (재시도 없음), 앞 문장 이어받기 끔 (짧은 명령용)
  - 인식 결과를 명령어 목록과 비교해 가까우면 그 명령어로 보정 (--no-snap 으로 끔)

참고: kimm_whisper (jspark861102) 의 구조를 수업용으로 간추림.
"""
import argparse
import difflib
import time
from queue import Queue

import numpy as np
import rclpy
import speech_recognition as sr
from std_msgs.msg import String
import torch
import whisper

# Whisper 가 무음 · 잡음에서 지어내는 대표적인 문장 — 발행하지 않는다
IGNORE = ['시청해주셔서', '구독', '좋아요', 'MBC', '자막']

# 로봇 명령어 — 인식 유도(initial_prompt)와 보정(snap)에 쓴다
# 발행되는 문장: 키 / 비교에 쓰는 동사 표현(자주 나오는 오인식 포함): 값
COMMANDS = {
    '물건 잡아':   ['잡아', '잡아줘', '집어', '들어', '자바', '자봐'],
    '물건 내려놔': ['내려놔', '내려놓아', '내려줘', '놓아', '놔', '노아', '내려와', '내려나'],
    '멈춰':        ['멈춰', '멈쳐', '멈처', '정지', '그만'],
}


def snap(text, threshold=0.75, margin=0.2):
    """인식 결과의 동사 부분이 명령어 하나와 충분히 비슷하면 그 명령어로 바꾼다."""
    t = ''.join(text.split()).strip('.!?,~')
    t = t.replace('물건', '').replace('요', '') or t     # '물건' / 존댓말 '요' 는 비교에서 뺀다
    best = {}
    for cmd, aliases in COMMANDS.items():
        best[cmd] = max(difflib.SequenceMatcher(None, t, a).ratio() for a in aliases)
    ranked = sorted(best.items(), key=lambda kv: kv[1], reverse=True)
    (cmd, s1), (_, s2) = ranked[0], ranked[1]
    if s1 >= threshold and s1 - s2 >= margin:
        return cmd, s1
    return None, s1


def main():
    ap = argparse.ArgumentParser(description='마이크 → 텍스트 (실시간) → /voice_cmd')
    ap.add_argument('--model', default='base', help='tiny/base/small/medium/turbo')
    ap.add_argument('--lang', default='ko')
    ap.add_argument('--energy', type=int, default=None,
                    help='발화로 판단할 소리 크기 임계값 (기본: 주변 소음에서 자동 계산)')
    ap.add_argument('--phrase', type=float, default=3.0,
                    help='한 덩어리로 자를 최대 길이(초)')
    ap.add_argument('--prompt', default='',
                    help="Whisper initial_prompt (기본 끔 — 켜면 잡음을 명령어로 지어낼 수 있다)")
    ap.add_argument('--no-snap', action='store_true', help='명령어 보정 끄기')
    ap.add_argument('--no-speech', type=float, default=0.4,
                    help='이 값보다 no_speech 확률이 높으면 잡음으로 보고 버린다')
    ap.add_argument('--pause', type=float, default=0.5,
                    help='말이 끝났다고 볼 침묵 길이(초) — 줄이면 반응이 빨라진다 (기본 0.8 → 0.5)')
    ap.add_argument('--min-len', type=float, default=0.4,
                    help='이보다 짧은 소리(초)는 버린다 (딸깍 · 기침 등)')
    args, _ = ap.parse_known_args()

    rclpy.init()
    node = rclpy.create_node('whisper_mic')
    pub = node.create_publisher(String, '/voice_cmd', 10)

    model = whisper.load_model(args.model)
    use_fp16 = torch.cuda.is_available()
    print(f'[{args.model}] 준비 완료 (GPU: {use_fp16}). 말해 보세요. Ctrl+C 로 종료.\n')

    data_queue = Queue()
    recorder = sr.Recognizer()
    recorder.dynamic_energy_threshold = False        # 임계값 고정 — 예측 가능하게
    recorder.pause_threshold = args.pause            # 말 끝 판단을 빠르게 → 지연 감소
    recorder.non_speaking_duration = min(0.3, args.pause)

    source = sr.Microphone(sample_rate=16000)        # Whisper 가 16kHz 를 쓴다
    with source:
        recorder.adjust_for_ambient_noise(source)    # 주변 소음에서 임계값 자동 계산
    if args.energy is not None:                      # 인자를 준 경우에만 덮어쓴다
        recorder.energy_threshold = args.energy
    print(f'소리 임계값: {recorder.energy_threshold:.0f} '
          f'(조용한데 반응이 없으면 --energy 로 낮추십시오)')

    def on_audio(_, audio: sr.AudioData):
        # 앞의 음성을 아직 처리 중이면 새 입력을 버린다.
        # 그러지 않으면 말이 쌓여 인식 결과가 점점 밀린다.
        if data_queue.empty():
            data_queue.put(audio.get_raw_data())

    stop = recorder.listen_in_background(source, on_audio,
                                         phrase_time_limit=args.phrase)
    try:
        while True:
            if data_queue.empty():
                time.sleep(0.05)                     # 말을 기다리는 동안 CPU 를 쉬게 한다
                continue
            raw = b''.join(data_queue.queue)
            data_queue.queue.clear()
            if len(raw) / 2 / 16000 < args.min_len:     # int16 = 2 bytes, 16 kHz
                continue

            # int16 PCM → whisper 가 받는 float32 (-1.0 ~ 1.0)
            audio_np = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
            result = model.transcribe(audio_np, language=args.lang, fp16=use_fp16,
                                      initial_prompt=args.prompt or None,
                                      temperature=0.0,
                                      condition_on_previous_text=False)
            text = result['text'].strip()
            if not text:
                continue
            # 말소리가 아니라고 판단한 덩어리 (잡음에서 프롬프트 단어를 지어내는 경우 방지)
            segs = result.get('segments', [])
            if segs and min(sg.get('no_speech_prob', 0.0) for sg in segs) > args.no_speech:
                print(f'(잡음으로 판단) {text}', flush=True)
                continue
            if len(text) < 2 or any(w in text for w in IGNORE):
                print(f'(무시) {text}', flush=True)
                continue
            if not args.no_snap:
                cmd, score = snap(text)
                if cmd is None:
                    print(f'(명령 아님 {score:.2f}) {text}', flush=True)
                    continue
                if cmd != text:
                    print(f'(보정 {score:.2f}) {text} -> {cmd}', flush=True)
                text = cmd
            print(text, flush=True)
            pub.publish(String(data=text))           # → llm_cmd.py
    except KeyboardInterrupt:
        print('\n종료')
    finally:
        stop(wait_for_stop=False)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()