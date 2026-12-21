"""ROSA (NASA-JPL ROS Agent): robota doga diliyle komut ver. Kullanim: ros2 run swarm_sim rosa_agent [model]"""
import json
import sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import String
from langchain.agents import tool
from langchain_ollama import ChatOllama
from rosa import ROSA

rclpy.init()
_node = Node('rosa_tools')
_pub = _node.create_publisher(Point, '/goal', 10)
_last = {'s': 'durum henuz yok'}
_node.create_subscription(String, '/avoid/status', lambda m: _last.update(s=m.data), 10)


@tool
def robot_hedef_belirle(x: float, y: float) -> str:
    """Robotu (x, y) noktasina gonder. Parkur x:0-24, y:-6..6 arasinda; sutunlardan robot kendisi kacinir."""
    _pub.publish(Point(x=float(x), y=float(y), z=0.0))
    return f'Hedef ({x}, {y}) olarak gonderildi.'


@tool
def robot_durumu() -> str:
    """Robotun guncel durumunu (konum, hedef, hedefe mesafe, durum) dondurur."""
    for _ in range(5):
        rclpy.spin_once(_node, timeout_sec=0.3)
    return _last['s']


def main():
    model = sys.argv[1] if len(sys.argv) > 1 else 'gemma12b-agentic'
    llm = ChatOllama(model=model, temperature=0)
    agent = ROSA(ros_version=2, llm=llm, tools=[robot_hedef_belirle, robot_durumu], verbose=False)
    print(f'ROSA hazir ({model}). Ornek: "robotu 20,3 noktasina gonder", "robot nerede?"  (cikis: q)')
    while True:
        q = input('> ').strip()
        if q in ('q', 'quit', 'cik'):
            break
        print(agent.invoke(q))


if __name__ == '__main__':
    main()
