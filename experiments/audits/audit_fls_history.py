"""Read-only audit of archived Stonefish FLS trials. Never infer a factor from a ping."""
import argparse
import json
from pathlib import Path
import re
import yaml
from fls_profile import FLS_TOPIC, LEGACY_TOPIC


def audit(run):
    conf = run/'config_snapshot'
    events = {}
    pilot = run/'pilot.jsonl'
    if pilot.exists():
        with pilot.open() as stream:
            for line in stream:
                if 'task_started' in line or 'task_finished' in line or 'run_failed' in line:
                    event = json.loads(line)
                    events[event['event']] = event['source_ns']
    factors = []
    configured = False
    log = run/'run.log'
    if log.exists():
        with log.open('rb') as stream:
            for line in stream:
                if b'[SVIN_SONAR_CONFIG]' in line and LEGACY_TOPIC.encode() in line:
                    configured = True
                if b'[STAGE2_SONAR_FACTOR]' in line:
                    stamp = re.search(rb'frame_ns=(\d+)',line)
                    if stamp:
                        factors.append(int(stamp[1]))
    start, end = events.get('task_started'), events.get('task_finished',events.get('run_failed'))
    task = None
    if configured and factors and start and end:
        task = sum(start <= t < end for t in factors)
    bag = run/'raw/metadata.yaml'
    counts = {}
    if bag.exists():
        meta = yaml.safe_load(bag.read_text())['rosbag2_bagfile_information']
        counts = {r['topic_metadata']['name']:r['message_count'] for r in meta['topics_with_message_count']
                  if r['topic_metadata']['name'].startswith('/bluerov2/')}
    return dict(msis_config=configured, failed='run_failed' in events, msis_messages=counts.get(LEGACY_TOPIC),
                fls_messages=counts.get(FLS_TOPIC), recorded=counts,
                native_logged=len(factors) or None, msis_task=task,
                face_track=(conf/'b0_face_track').exists())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('root',type=Path)
    ap.add_argument('output',type=Path)
    args = ap.parse_args()
    rows = {str(p.parent.parent.relative_to(args.root)):audit(p.parent.parent)
            for p in sorted(args.root.rglob('config_snapshot/robot.scn'))
            if 'type="fls"' in p.read_text()}
    args.output.with_suffix('.json').write_text(json.dumps(rows,indent=2)+'\n')
    lines = ['# FLS 历史输入审计','',
             '配置列来自 SVIN_SONAR_CONFIG。消息数来自录包元数据。因子按日志记录条数统计，任务段按 frame_ns 落在任务开始至结束或失败前计算。缺少记录或时间边界记为 —。因子数量无法量化对轨迹的影响。FLS 消息数不能证明参与定位。','',
             '|相对目录|MSIS 配置日志|MSIS 消息|FLS 消息|原生声呐因子全程|任务段 MSIS 因子|',
             '|---|---|---|---|---|---|']
    for name,r in rows.items():
        values = [r[k] for k in ('msis_messages','fls_messages','native_logged','msis_task')]
        lines.append('|'+name+'|'+('有' if r['msis_config'] else '—')+'|'+'|'.join(
            str(v) if v is not None else '—' for v in values)+'|')
    args.output.with_suffix('.md').write_text('\n'.join(lines)+'\n')
    print(len(rows),sum(r['msis_config'] for r in rows.values()),sum(bool(r['msis_task']) for r in rows.values()))


if __name__ == '__main__':
    main()
