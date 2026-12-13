"""Turn an upstream Main_*.m script into a headless GNU Octave script.

Usage: python3 prepare_main.py <Main_xxx.m> <output.m>

Keeps the upstream trajectory-optimisation section unchanged in substance
(from "%% Robot Parameters and Dynamics Generation" to the solve call) and:
  * drops the MATLAB-desktop path setup at the top (matlab.desktop.editor,
    bundled MATLAB CasADi, Windows HSL path); the Octave driver sets paths,
  * drops the plotting / animation / Simulink part after "%% Plot",
  * rewrites MATLAB string comparisons  X == "abc"  as  strcmp(X, "abc")
    (Octave strings are char arrays),
  * lets the driver choose the integration method through VITO_METHOD,
  * silences the backspace progress counters (they flood a log file).
"""
import re
import sys


def convert(src_text):
    lines = src_text.splitlines()
    start = next(i for i, ln in enumerate(lines)
                 if ln.startswith('%% Robot Parameters and Dynamics Generation'))
    end = next(i for i, ln in enumerate(lines)
               if i > start and re.match(r'^%% Plot\s*$', ln))
    body = lines[start:end]

    last_method = max(i for i, ln in enumerate(body)
                      if re.match(r'^\s*%?\s*INTEGRATION_METHOD\s*=', ln))
    body.insert(last_method + 1,
                'if exist("VITO_METHOD", "var") && ~isempty(VITO_METHOD), '
                'INTEGRATION_METHOD = VITO_METHOD; end')

    out = []
    for ln in body:
        ln = re.sub(r'([A-Za-z_]\w*)\s*==\s*"(\w*)"', r'strcmp(\1, "\2")', ln)
        ln = ln.replace('fprintf([deleteStr, msg]);', '% progress counter removed')
        out.append(ln)
    return '\n'.join(out) + '\n'


def main():
    with open(sys.argv[1], encoding='utf-8') as fin:
        text = fin.read()
    with open(sys.argv[2], 'w', encoding='utf-8') as fout:
        fout.write(convert(text))


if __name__ == '__main__':
    main()
