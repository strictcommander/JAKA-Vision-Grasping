"""单独检测三指直接张开。只有显式给出选项才允许执行，不能用于机械臂运动。"""
import argparse
from pathlib import Path
import sys
from threading import Event
from time import monotonic, sleep
from math import dist
import json

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0]=[str(HERE.parent/f) for f in ("台面标定源码","联合标定源码")]
from hand import Hand, ZERO_DEG, at_zero
from heights import read_pose
from grip_motion import Gripper, load_profiles, OPEN_COMMAND, MIN_CLOSE_SPEED, MAX_CLOSE_SPEED


class MeasuredHand(Hand):
    previous = None
    commands = None
    def read(self, verify=True):
        s = super().read(verify)
        state = (s["angles_deg"],s["currents_ma"],s["velocity_raw"])
        if state != self.previous:
            print(f"{monotonic():.3f} 反馈",*state,flush=True)
        self.previous = state
        return s

    def send(self, finger, angle, setting):
        if self.commands is None:
            self.commands = set()
        i = finger - 1
        if (finger not in (1, 2, 3) or finger in self.commands or angle != OPEN_COMMAND[i]
                or angle > self.previous[0][i] or setting != 200):
            raise RuntimeError("张开试验只准每指向张开位置发送一次目标。")
        self.commands.add(finger)
        print(f"{monotonic():.3f} 张开 {finger} {angle:.1f}°",flush=True)
        super().send(finger,angle,setting)


def prepare(speed):
    # 仅在初始点、空手零位时准备下一轮试验。限制在已有棒球标定角度内。
    h = Hand()
    try:
        h.connect()
        start=h.read()
        if not at_zero(start):
            raise RuntimeError(f"当前未归零，未做往返准备。{start}")
        initial=OPEN_COMMAND
        targets=[23.5,13.,19.]
        if any(t-a > 7 for t,a in zip(targets,initial)):
            raise RuntimeError("准备行程超过试验范围。")
        print("准备前",start["angles_deg"],flush=True)
        actual=list(initial)
        for k in range(1,15):
            step=monotonic()+.5/speed
            while True:
                s=h.read()
                actual=s["angles_deg"]
                if any(a>t+1. or a<z-1. for a,z,t in zip(actual,ZERO_DEG,targets)):
                    raise RuntimeError(f"准备时超出试验行程。{actual}")
                if monotonic()>=step:
                    break
                sleep(.025)
            for j,first in enumerate(initial):
                goal=first+.5*k
                if goal<=targets[j] and goal-actual[j] <= 4.5:
                    h.send(j+1,goal,200)
        sleep(.55)
        end=h.fresh()
        print("准备后",end,flush=True)
        if any(end["velocity_raw"]) or any(abs(i)>10 for i in end["currents_ma"]):
            raise RuntimeError("请核对空手停稳情况。")
    finally:
        h.close()


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument("--open", action="store_true",required=True,help="每指直接发一次张开目标")
    cli.add_argument("--ball", choices=["baseball","tennis","pingpong"],required=True)
    cli.add_argument("--speed",type=float,required=True,help="只控制收紧，空手准备仍限制在 1°/s 以内")
    cli.add_argument("--empty-cycle",action="store_true")
    arg=cli.parse_args()
    results=ROOT/"标定结果"
    home=json.loads(max((results/"初始位置").glob("初始位置_*.json")).read_text(encoding="utf-8"))
    pose=read_pose()
    if (dist(pose["actual_position"],home["actual_position"])>.25 or
        any(pose[k]!=home[k] for k in ("current_tool_id","current_user_id"))):
        raise ValueError("机械臂不在初始位置。")
    profile=load_profiles(results)[arg.ball]
    if (profile.current_tool_id, profile.current_user_id) != (pose["current_tool_id"], pose["current_user_id"]):
        raise ValueError("当前工具或用户坐标系和三指记录不一致。")
    if not MIN_CLOSE_SPEED <= arg.speed <= MAX_CLOSE_SPEED:
        raise ValueError("速度超出测试范围。")
    if arg.empty_cycle:
        from multiprocessing import get_context
        stage=get_context("spawn").Process(target=prepare,args=(min(1.,arg.speed),))
        stage.start()
        stage.join()
        if stage.exitcode:
            raise RuntimeError("空手准备未完成。")
    with Gripper(profile, Event(), factory=MeasuredHand, speed=arg.speed,
                 on_pause=lambda reason:print("暂停",reason,flush=True),
                 on_resume=lambda:print("继续",flush=True)) as hand:
        print("张开结果",hand.open(),flush=True)
        sleep(.7)


if __name__=="__main__":
    main()
