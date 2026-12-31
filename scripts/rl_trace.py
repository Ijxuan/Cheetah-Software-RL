"""Inspect an LCM log, or optionally reconstruct HIM features on a logging PC."""
import argparse
from collections import Counter
import hashlib
from pathlib import Path
import sys

import lcm

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'lcm-types/python'))
from rl_onnx_trace_lcmt import rl_onnx_trace_lcmt
from rl_estimator_replay_lcmt import rl_estimator_replay_lcmt

from rl_nav_trace_lcmt import rl_nav_trace_lcmt

NAV = 'rl_nav_trace'
TRACE = 'rl_onnx_trace'
DERIVED = 'rl_estimator_replay'


class Replay:
    def __init__(self, path):
        import numpy as np
        import onnx
        from onnx.reference import ReferenceEvaluator
        self.np = np
        print('Model SHA256', hashlib.sha256(path.read_bytes()).hexdigest())
        model = onnx.load(path)
        actor = next(n for n in model.graph.node
                     if n.op_type == 'Gemm' and n.input[1] == 'actor.0.weight')
        concat = next(n for n in model.graph.node if n.output[0] == actor.input[0])
        if concat.op_type != 'Concat' or len(concat.input) != 3:
            raise ValueError('Expected HIM actor input [obs45, velocity3, latent16]')
        self.input_name = model.graph.input[0].name
        self.outputs = [model.graph.output[0].name, *concat.input[1:]]
        self.runner = ReferenceEvaluator(model)

    def estimate(self, frame):
        np = self.np
        obs = np.asarray([frame.input], dtype=np.float32)
        action, vel, latent = self.runner.run(self.outputs, {self.input_name: obs})
        if (action.shape, vel.shape, latent.shape) != ((1, 12), (1, 3), (1, 16)):
            raise ValueError('Unexpected HIM tensor shapes')
        error = float(np.max(np.abs(action[0] - frame.raw_action)))
        if not error <= 1e-4 or not np.isfinite(vel).all() or not np.isfinite(latent).all():
            raise ValueError(f'Check deployed ONNX and observation data: action error {error}')
        msg = rl_estimator_replay_lcmt()
        msg.sequence, msg.cycle_us = frame.sequence, frame.cycle_us
        msg.actor_velocity, msg.latent = vel[0].tolist(), latent[0].tolist()
        msg.max_action_error = error
        return msg


def inspect(path, replay):
    counts, status, sources = Counter(), Counter(), Counter()
    last = nav = None
    nav_gaps = 0
    phases = Counter()
    pairs = set()
    observed = set()
    gaps = bad_time = 0
    worst_error, max_run, max_period = 0., 0, 0
    for event in lcm.EventLog(str(path), 'r'):
        counts[event.channel] += 1
        if event.channel == NAV:
            frame = rl_nav_trace_lcmt.decode(event.data)
            nav_gaps += int(nav is not None and frame.sequence != nav.sequence + 1)
            nav = frame
            phases[(nav.active_mode, nav.requested_mode, nav.phase)] += 1
            if nav.onnx_sequence:
                pairs.add((nav.cycle_us, nav.onnx_sequence))
            continue
        if event.channel != TRACE:
            continue
        m = rl_onnx_trace_lcmt.decode(event.data)
        if last:
            gaps += int(m.sequence != last.sequence + 1)
            max_period = max(max_period, m.cycle_us - last.cycle_us)
        last = m
        observed.add((m.cycle_us, m.sequence))
        status[m.status] += 1
        sources[m.command_source] += 1
        if m.status == 0:
            bad_time += int(not (0 < m.cycle_us <= m.run_start_us <= m.run_end_us
                                <= m.target_written_us <= m.publish_us))
            max_run = max(max_run, m.run_end_us - m.run_start_us)
            if replay:
                worst_error = max(worst_error, replay.estimate(m).max_action_error)
    print('Channel counts', dict(counts))
    if nav is not None:
        print('Navigation (active, requested, phase)', dict(phases))
        print('Nav discontinuities', nav_gaps, 'queue drops', nav.queue_drops,
              'publish errors', nav.publish_errors, 'unmatched inference frames',
              len(pairs ^ observed))
        if nav_gaps or nav.queue_drops or nav.publish_errors or pairs != observed:
            raise SystemExit('Check navigation/ONNX alignment, including log boundaries')
        if last is None:
            print('No stairs inference attempted in this recording')
            return
    if last is None:
        raise SystemExit('No rl_onnx_trace frames')
    print('Status', dict(status), 'command sources', dict(sources))
    print('Sequence discontinuities', gaps, 'invalid timestamps', bad_time,
          'cumulative queue drops', last.queue_drops, 'publish errors', last.publish_errors)
    print('Max Run us', max_run, 'max ONNX interval us (includes flat operation)', max_period)
    if replay and status[0]:
        print('Max absolute action replay error', worst_error)
    if gaps or bad_time or last.queue_drops or last.publish_errors or status[0] != counts[TRACE]:
        raise SystemExit(1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--log', type=Path)
    source.add_argument('--live', action='store_true', help='Publish derived features on PC only')
    parser.add_argument('--model', type=Path, help='Exact deployed ONNX for replay')
    args = parser.parse_args()
    if args.live and not args.model:
        parser.error('--live requires --model')
    replay = Replay(args.model) if args.model else None
    if args.log:
        inspect(args.log, replay)
        return

    bus = lcm.LCM()

    def callback(channel, data):
        frame = rl_onnx_trace_lcmt.decode(data)
        if frame.status == 0:
            bus.publish(DERIVED, replay.estimate(frame).encode())

    bus.subscribe(TRACE, callback).set_queue_capacity(8)
    while True:
        bus.handle()


if __name__ == '__main__':
    main()
