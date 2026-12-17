#!/usr/bin/env python3
"""Show the R1 A5/A7 motor-slot mapping from the bundled vendor examples."""
import argparse


def joint_map(model):
    arm = ['shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow', 'wrist_roll']
    if model == 'A7':
        arm += ['wrist_pitch', 'wrist_yaw']
    rows = [(base + i, side + '_' + name) for side, base in (('left', 15), ('right', 22)) for i, name in enumerate(arm)]
    return rows + [(29, 'head_pitch'), (30, 'head_yaw')]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', required=True, choices=('A5', 'A7'))
    args = parser.parse_args()
    print(f'R1 {args.model} arm/head slots from vendor example (verify hardware):')
    for slot, name in joint_map(args.model):
        print(f'{slot:2}  {name}')
    print('Other slots are not mapped by this script.')


if __name__ == '__main__':
    main()
