#!/usr/bin/env python3
"""12주차 — LLM 파싱 노드: 자연어 명령 → 검증된 미션 JSON (파이널 프로젝트 버전).

/voice_cmd(String) 를 받아 로컬 Ollama에 보내고, JSON 스키마 검증을
통과한 경우에만 /mission_goal(String) 로 발행한다.
검증된 명령은 final_core 가 알아듣는 문자열로 바꿔 /mission_cmd(String) 로도 발행한다.

  conda activate ire_ai
  python3 llm_cmd.py                                   # 기본 모델 llama3.2:3b
  python3 llm_cmd.py --ros-args -p model:=qwen3.5:4b   # 다른 모델 (ollama pull 로 먼저 받기)
  ros2 topic pub --once /voice_cmd std_msgs/msg/String "{data: '물건 잡아'}"

  "물건 잡아" -> pick  (final_core: A로 이동 → 마커 0 주차 → Pick)
  "물건 내려놔" -> place (final_core: C로 이동 → 마커 1 주차 → Place)
  "멈춰"      -> stop

생각(thinking) 모드가 있는 모델(qwen3.5 · gemma4 등)은 답 전에 긴 추론을 하느라
CPU 에서 수십 초가 걸리므로 think: False 로 끄고 보낸다.

원칙: LLM은 조타수가 아니라 통역사 — 출력은 반드시 검증 후 사용.
"""
import json
import re

import requests
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

OLLAMA_URL = 'http://localhost:11434/api/generate'
SYSTEM = (
    '너는 로봇 명령 파서다. 한국어 명령을 JSON 한 개로만 바꿔라.\n'
    '형식: {"action": "pick|place|navigate|stop|none", "target": "A|C|null"}\n'
    '규칙:\n'
    '- 물건을 잡기/집기/들기 (잡아, 집어, 들어, 가져와) -> {"action": "pick", "target": null}\n'
    '- 물건을 놓기/내려놓기 (놓아, 놔, 내려놔, 내려놓아) -> {"action": "place", "target": null}\n'
    '- A나 C 지점으로 이동 -> {"action": "navigate", "target": "A"} 또는 "C"\n'
    '- 멈춰, 정지, 그만 -> {"action": "stop", "target": null}\n'
    '- 로봇 명령이 아닌 말 -> {"action": "none", "target": null}\n'
    '예시:\n'
    '명령: 물건 잡아 -> {"action": "pick", "target": null}\n'
    '명령: 물건 놓아 -> {"action": "place", "target": null}\n'
    '명령: 물건 내려놓아 -> {"action": "place", "target": null}\n'
    '명령: 물건 내려놔 -> {"action": "place", "target": null}\n'
    '명령: C지점으로 가 -> {"action": "navigate", "target": "C"}\n'
    '명령: 멈춰 -> {"action": "stop", "target": null}'
)
# 'none'(로봇 명령이 아닌 말)은 허용 목록에 없으므로 검증 탈락 → 무시된다.
# (원본처럼 모르는 말을 stop 으로 바꾸면, 주행 중 주변 말소리에 미션이 취소된다)
ALLOWED = {'navigate', 'pick', 'place', 'stop'}
TO_MISSION = {'pick': 'pick', 'place': 'place', 'stop': 'stop'}

# 코드 검증용 키워드 — 문장에 이 말이 있으면 LLM 답과 다를 때 이쪽을 믿는다
# (llama3.2:3b 는 한국어를 공식 지원하지 않아 '내려놔'를 pick 으로 답하는 경우가 있다)
KEYWORDS = [('place', ('내려', '놓', '놔')),
            ('pick', ('잡', '집')),
            ('stop', ('멈', '정지', '그만'))]


def keyword_action(text):
    for action, words in KEYWORDS:
        if any(w in text for w in words):
            return action
    return None


class LlmCmd(Node):
    def __init__(self):
        super().__init__('llm_cmd')
        self.declare_parameter('model', 'llama3.2:3b')
        self.create_subscription(String, '/voice_cmd', self.on_cmd, 10)
        self.pub = self.create_publisher(String, '/mission_goal', 10)
        self.cmd_pub = self.create_publisher(String, '/mission_cmd', 10)   # → final_core
        self.get_logger().info(f'llm_cmd ready — 모델 {self.get_parameter("model").value} '
                               '(Ollama 서버가 떠 있어야 한다)')

    def on_cmd(self, msg):
        self.get_logger().info(f'voice: {msg.data}')
        payload = {'model': self.get_parameter('model').value,
                   'prompt': SYSTEM + '\n명령: ' + msg.data,
                   'format': 'json', 'stream': False, 'think': False,   # think: 생각 모드 끄기
                   'keep_alive': '30m',                                 # 모델을 메모리에 유지 (첫 응답 지연 방지)
                   'options': {'temperature': 0, 'num_predict': 40}}    # 매번 같은 답 · 짧은 JSON 만
        try:
            body = requests.post(OLLAMA_URL, json=payload, timeout=30).json()
            if 'think' in body.get('error', ''):          # think 를 거부하는 모델 · Ollama 버전 → 빼고 다시
                del payload['think']
                body = requests.post(OLLAMA_URL, json=payload, timeout=30).json()
            if 'error' in body:                           # 예: 모델 미설치 → ollama pull
                raise RuntimeError(body['error'])
            m = re.search(r'\{.*\}', body['response'], re.S)   # 앞뒤에 설명이 붙어도 { … } 만 꺼낸다
            plan = json.loads(m.group(0) if m else body['response'])
        except Exception as e:                            # 연결 실패 · 시간 초과 · 모델 없음 · JSON 오류
            self.get_logger().warn(f'LLM 실패: {type(e).__name__}: {e}')
            plan = None
        # 코드 검증: 키워드와 LLM 답이 다르면 키워드를 따른다
        kw = keyword_action(msg.data)
        if kw and (not isinstance(plan, dict) or plan.get('action') != kw):
            self.get_logger().warn(f'LLM 답 {plan} -> 키워드로 보정: {kw}')
            plan = {'action': kw, 'target': None}
        if not isinstance(plan, dict) or plan.get('action') not in ALLOWED:   # 검증 = 실행 허가
            self.get_logger().warn(f'검증 탈락: {plan}')
            return
        self.pub.publish(String(data=json.dumps(plan, ensure_ascii=False)))
        self.get_logger().info(f'mission: {plan}')

        # 검증된 JSON → final_core 명령
        action = plan['action']
        if action == 'navigate':
            t = str(plan.get('target') or '').strip().upper()[:1]
            cmd = {'A': 'goto_a', 'C': 'goto_c'}.get(t)
        else:
            cmd = TO_MISSION[action]
        if cmd:
            self.cmd_pub.publish(String(data=cmd))
            self.get_logger().info(f'-> /mission_cmd: {cmd}')
        else:
            self.get_logger().warn(f'target 을 모름: {plan}')


def main():
    rclpy.init()
    node = LlmCmd()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()