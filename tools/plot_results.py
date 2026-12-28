#!/usr/bin/env python3
# SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
# SPDX-FileCopyrightText: (c) 2026 norxs Technology LLC <contact@norxs.com>
"""
@file       plot_results.py
@brief      Draws the figures of the README from the output of the safety components.
@author     norxs-lab
@copyright  (c) 2026 norxs Technology LLC. All rights reserved.

  mkdir -p results
  ./build/test/unit_tests --trace results
  python3 tools/plot_results.py results          # writes docs/img
  python3 tools/plot_results.py --check results  # compares
  python3 tools/plot_results.py --run build/test/unit_tests  # runs the components and compares, used by ctest
"""

import argparse
import csv
import os
import re
import subprocess
import sys
import tempfile

WIDTH = 976
HEIGHT = 424
LEFT, RIGHT, TOP, BOTTOM = 84, 930, 112, 356
INK, GREY, BLUE, STEEL, RED, RULE = '#10151f', '#4a5568', '#0869c9', '#7f9db5', '#c8261c', '#dde2e9'
STYLE = """
.bg{fill:#fff;stroke:#dde2e9}
text{font-family:'IBM Plex Sans','Segoe UI',Roboto,Helvetica,Arial,sans-serif;fill:#4a5568;font-size:13px}
.title{font-size:16px;font-weight:600;fill:#10151f}
.name{font-weight:600;fill:#10151f}
"""


class Axis:
    """A linear scale from values to pixels."""

    def __init__(self, low, high, start, end):
        self.low, self.high, self.start, self.end = low, high, start, end

    def __call__(self, value):
        return self.start + (value - self.low) * (self.end - self.start) / (self.high - self.low)


def text(x, y, content, anchor='start', cls=''):
    return '<text x="%.1f" y="%.1f" text-anchor="%s"%s>%s</text>' % (
        x, y, anchor, ' class="%s"' % cls if cls else '', content)


def line(points, color, width=2.0, dash=''):
    path = ' '.join('%.1f,%.1f' % p for p in points)
    return '<polyline points="%s" fill="none" stroke="%s" stroke-width="%g" stroke-linejoin="round"%s/>' % (
        path, color, width, ' stroke-dasharray="%s"' % dash if dash else '')


def grid(x, y, x_ticks, y_ticks, x_label, y_label):
    """Horizontal grid lines, tick labels and the names of the axes."""
    out = []
    for value in y_ticks:
        out.append(line([(LEFT, y(value)), (RIGHT, y(value))], RULE if value != y.low else GREY, 1.0))
        out.append(text(LEFT - 10, y(value) + 4.5, '{:,}'.format(value), 'end'))
    for value in x_ticks:
        out.append(line([(x(value), BOTTOM), (x(value), BOTTOM + 5)], GREY, 1.0))
        out.append(text(x(value), BOTTOM + 21, '{:,}'.format(value), 'middle'))
    out.append(text(RIGHT, BOTTOM + 44, x_label, 'end'))
    out.append(text(LEFT - 56, TOP - 16, y_label))
    return out


def figure(title, description, body):
    return '\n'.join([
        '<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d" role="img" aria-labelledby="t d">'
        % (WIDTH, HEIGHT, WIDTH, HEIGHT),
        '<title id="t">%s</title>' % title,
        '<desc id="d">%s</desc>' % description,
        '<style>%s</style>' % STYLE,
        '<rect class="bg" x="0.5" y="0.5" width="%d" height="%d" rx="6"/>' % (WIDTH - 1, HEIGHT - 1),
        text(28, 36, title, cls='title')] + body + ['</svg>', ''])


def rows(directory, name):
    with open(os.path.join(directory, name), newline='', encoding='utf-8') as file:
        return [{key: float(value) for key, value in row.items()} for row in csv.DictReader(file)]


def same(drawn, stored):
    """Equal text, and numbers that differ by a quarter of a pixel at most."""
    number = re.compile(r'-?\d+\.\d+')
    a, b = number.findall(drawn), number.findall(stored)
    return (number.sub('#', drawn) == number.sub('#', stored)
            and all(abs(float(p) - float(q)) <= 0.25 for p, q in zip(a, b)))


def envelope(directory):
    """Largest steering angle that the arbitrator passes on."""
    data = rows(directory, 'envelope.csv')
    x, y = Axis(0, 150, LEFT, RIGHT), Axis(0, 12, BOTTOM, TOP)
    body = grid(x, y, range(0, 151, 25), range(0, 13, 3), 'speed, in km/h', 'degrees at the wheel')
    for k, (friction, color) in enumerate(((0.8, BLUE), (0.4, STEEL), (0.1, INK))):
        points = [(row['speed_mps'] * 3.6, row['angle_deg']) for row in data if row['friction'] == friction]
        body.append(line([(x(v), y(a)) for v, a in points if a <= 12.0 and v <= 150], color, 2.4))
        body.append(line([(x(100), y(9 - k)), (x(106), y(9 - k))], color, 2.4))
        body.append(text(x(108), y(9 - k) + 4.5, 'road friction %.1f' % friction, cls='name'))
    body.append(text(28, 57, 'Output of the safety arbitrator for a request of 36 degrees, the lock angle. '
                             'Wheelbase 2.85 m, margin 30 %.'))
    return figure('Steering envelope over speed and road friction',
                  'Three falling lines. The permitted angle decreases with the speed and with lower friction.', body)


def response(directory):
    """A steering request that jumps out of the envelope, and what reaches the chassis."""
    data = rows(directory, 'response.csv')
    x, y = Axis(0, 1000, LEFT, RIGHT), Axis(0, 14, BOTTOM, TOP)
    body = grid(x, y, range(0, 1001, 100), range(0, 15, 2), 'time, in ms', 'degrees at the wheel')
    for key, color, width in (('requested_deg', STEEL, 2.0), ('passed_on_deg', BLUE, 2.8)):
        points = []
        for row in data:
            if points:
                points.append((x(row['time_ms']), points[-1][1]))
            points.append((x(row['time_ms']), y(row[key])))
        body.append(line(points, color, width))
    body.append(text(x(560), y(12) - 9, 'request of the perception computer', cls='name'))
    body.append(text(x(420), y(6.4), 'angle passed on to the chassis', cls='name'))
    body.append(text(x(420), y(6.4) + 18, 'limited in the same cycle, returned to zero in the safe state'))
    body.append(text(28, 57, 'Speed 54 km/h, friction 0.8, cycle 10 ms. The request jumps from 2 to 12 degrees at 200 ms.'))
    return figure('Reaction to a steering request outside the envelope',
                  'The request jumps to 12 degrees. The output rises to 4 degrees at most and returns to zero within 510 ms.', body)


FIGURES = {'envelope.svg': envelope, 'response.svg': response}

def produce(program, directory):
    """Let the components write their output."""
    subprocess.run([program, '--trace', directory], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('directory', nargs='?', help='directory with the CSV files')
    source.add_argument('--run', metavar='PROGRAM', help='test program that writes the CSV files; implies --check')
    parser.add_argument('--check', action='store_true', help='compare with docs/img, write nothing')
    arguments = parser.parse_args()
    if arguments.run:
        with tempfile.TemporaryDirectory() as directory:
            produce(os.path.abspath(arguments.run), directory)
            return compare_or_write(directory, True)
    return compare_or_write(arguments.directory, arguments.check)


def compare_or_write(directory, check):
    """Draw every figure; compare it with the file in docs/img, or write that file."""
    target = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'docs', 'img')
    failed = False
    for name, draw in FIGURES.items():
        path = os.path.join(target, name)
        drawn = draw(directory)
        if not check:
            with open(path, 'w', encoding='utf-8') as file:
                file.write(drawn)
            print('wrote docs/img/%s' % name)
            continue
        with open(path, encoding='utf-8') as file:
            equal = same(drawn, file.read())
        print('docs/img/%s %s' % (name, 'agrees' if equal else 'DIFFERS from the results'))
        failed = failed or not equal
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
