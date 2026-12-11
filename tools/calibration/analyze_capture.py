"""Summarize real MCAL CSV without assuming that command current is measured current."""
import csv
import math
import sys
from pathlib import Path


def analyze(path):
    groups = {}
    with open(path, encoding='utf-8-sig', newline='') as source:
        for row in csv.DictReader(source):
            if int(float(row['trial'])) == 0:
                continue
            key = (row['trial'], row['axis'])
            # Ignore pre/post-motion holds for peak and error calculations.
            if int(float(row['state'])) not in (1, 2):
                continue
            group = groups.setdefault(key, dict(command_peak=0, feedback_peak=0,
                                                  final_error=None, settle_ms=None,
                                                  valid_samples=0, software_only=False, test_mode=row.get('test_mode','position'), error_unit='rpm' if row.get('test_mode')=='speed' else ('rotor deg' if int(float(row['axis']))>=6 else 'mm/deg')))
            axis = int(float(row['axis']))
            group['software_only'] = axis in (4, 5)
            if axis not in (4, 5) and row['feedback_valid'] == '1.0':
                group['valid_samples'] += 1
                for column, target in [('command_current_raw', 'command_peak'),
                                       ('feedback_current_raw', 'feedback_peak')]:
                    value = float(row[column])
                    if math.isfinite(value):
                        group[target] = max(group[target], abs(value))
            if group['test_mode']=='speed':
                if int(float(row['state'])) == 1:
                    group['final_error'] = float(row['target_rpm'])-float(row['rpm'])
                continue
            if int(float(row['state'])) == 2:
                group['final_error'] = float(row['target'])-float(row['position'])
                group['settle_ms'] = float(row['settle_ms'])
    output = Path(path).with_suffix('.summary.csv')
    fields = ['trial', 'axis', 'command_peak', 'feedback_peak', 'final_error',
              'settle_ms', 'valid_samples', 'software_only', 'test_mode', 'error_unit']
    with output.open('w', encoding='utf-8-sig', newline='') as target:
        writer = csv.DictWriter(target, fieldnames=fields)
        writer.writeheader()
        for (trial, axis), group in groups.items():
            if group['software_only'] or not group['valid_samples']:
                group['command_peak'] = group['feedback_peak'] = ''
            writer.writerow(dict(trial=trial, axis=axis, **group))
    return output


if __name__ == '__main__':
    if len(sys.argv) != 2:
        raise SystemExit('用法: python analyze_capture.py capture.csv')
    print(analyze(sys.argv[1]))
