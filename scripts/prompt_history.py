#!/usr/bin/python3
#
#   prompt_history.py --  keep a full log of the prompts typed to Claude Code
#                         on this project
#
#   python3 -m scripts.prompt_history
#
#   Two files in IKdocs/:
#
#     prompt_log.jsonl          the archive:  one line per prompt,
#                               {"time", "session", "prompt", "source"}.
#                               The UserPromptSubmit hook in
#                               .claude/settings.local.json appends to it as
#                               each prompt is typed, so it is complete from
#                               2026-12-15 on.
#     IKBT_prompt_history.md    the readable version, written from the
#                               archive by this script:  counts, a table by
#                               week, and every prompt by date.
#
#   Each run first adds to the archive any prompt it does not yet hold, from
#   two other places:
#
#     - Claude Code's session transcripts, ~/.claude*/projects/<this repo>*/
#       *.jsonl.  Claude Code deletes these after cleanupPeriodDays (default
#       30;  set to 3650 in ~/.claude-UW/settings.json on 2026-12-15), which
#       is how the prompts of roughly 2026-10-04 to 2026-11-17 were lost.
#     - the existing IKBT_prompt_history.md, the only copy of the prompts
#       of 2026-09-15 to 2026-10-03.
#
#   The same prompt found twice (the hook and a transcript, or a resumed
#   session's copy of an older one) is kept once:  same text, same session
#   (first 8 characters) and within two minutes, or same text at the same
#   second.  Kept:  typed prompts and "[Request interrupted ...]".  Skipped:
#   task notifications, slash-command echoes, continuation summaries.
#
#   The .md's section "## Notes" is written by hand;  a run copies it
#   unchanged.
#
#   Copyright 2026 University of Washington
#
#   Developed by Blake Hannaford
#   BioRobotics Lab, University of Washington

import glob
import json
import os
import re
import sys
from collections import Counter, defaultdict
from datetime import datetime, timedelta, timezone

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARCHIVE = os.path.join(ROOT, 'IKdocs', 'prompt_log.jsonl')
HISTORY = os.path.join(ROOT, 'IKdocs', 'IKBT_prompt_history.md')

SKIP_PREFIXES = ('<task-notification', 'This session is being continued',
                 '<local-command', '<command-name>', '<command-message>',
                 'Caveat:')


def _say(msg):
    print(msg, flush=True)


def _t(s):
    '''An ISO time string as an aware datetime (UTC).'''
    return datetime.fromisoformat(s.replace('Z', '+00:00')).astimezone(timezone.utc)


def _iso(t):
    return t.strftime('%Y-%m-%dT%H:%M:%SZ')


#####################################################################
#
#   The three sources
#

def read_archive():
    out = []
    if os.path.isfile(ARCHIVE):
        with open(ARCHIVE) as f:
            for line in f:
                line = line.strip()
                if line:
                    e = json.loads(line)
                    e.setdefault('source', 'hook')
                    out.append(e)
    return out


def transcript_files():
    '''Top-level session transcripts of this repo (not subagents').'''
    cfg = os.environ.get('CLAUDE_CONFIG_DIR') or os.path.expanduser('~/.claude')
    key = ROOT.replace('/', '-')
    return sorted(glob.glob(os.path.join(cfg, 'projects', key + '*', '*.jsonl')))


def _text(content):
    '''The prompt text of a transcript user entry, or None if it is not one.'''
    if isinstance(content, str):
        return content
    if isinstance(content, list):
        if any(isinstance(b, dict) and b.get('type') == 'tool_result' for b in content):
            return None
        parts = [b.get('text', '') for b in content
                 if isinstance(b, dict) and b.get('type') == 'text']
        return '\n'.join(parts) if parts else None
    return None


def read_transcripts():
    out = []
    for path in transcript_files():
        with open(path) as f:
            for line in f:
                try:
                    e = json.loads(line)
                except ValueError:
                    continue
                if (e.get('type') != 'user' or e.get('isMeta') or e.get('isSidechain')
                        or e.get('isCompactSummary') or 'timestamp' not in e):
                    continue
                txt = _text((e.get('message') or {}).get('content'))
                if not txt or not txt.strip() or txt.lstrip().startswith(SKIP_PREFIXES):
                    continue
                out.append({'time': _iso(_t(e['timestamp'])),
                            'session': e.get('sessionId', os.path.basename(path)[:36]),
                            'prompt': txt, 'source': 'transcript'})
    return out


def read_history_md():
    '''Entries of the existing .md:  "### YYYY-MM-DD", then for each prompt
       "**HH:MM UTC · session xxxxxxxx**" and the prompt between ``` lines.'''
    out = []
    if not os.path.isfile(HISTORY):
        return out
    day, head, body, fence = None, None, [], None
    for line in open(HISTORY).read().split('\n'):
        if fence:
            if line == fence:
                txt = '\n'.join(body)
                if txt.strip() and not txt.lstrip().startswith(SKIP_PREFIXES):
                    out.append({'time': f'{day}T{head[0]}:00Z', 'session': head[1],
                                'prompt': txt, 'source': 'history_md'})
                fence, head, body = None, None, []
            else:
                body.append(line)
            continue
        m = re.fullmatch(r'### (\d{4}-\d\d-\d\d)', line)
        if m:
            day = m.group(1)
            continue
        m = re.fullmatch(r'\*\*(\d\d:\d\d) UTC · session (\w+)\*\*', line)
        if m:
            head = m.groups()
            continue
        if re.fullmatch(r'`{3,}', line) and head and day:
            fence = line
    return out


def hand_notes():
    '''The "## Notes" section of the existing .md, unchanged.'''
    if not os.path.isfile(HISTORY):
        return ''
    s = open(HISTORY).read()
    m = re.search(r'^## Notes\n.*?(?=^## The log)', s, flags=re.S | re.M)
    if not m:
        return ''
    #  the '---' rule before '## The log' is written by write_history()
    return re.sub(r'\n-{3,}\s*$', '', m.group(0).rstrip()).rstrip() + '\n\n'


#####################################################################
#
#   Merge, and write
#

def merge(entries):
    """Each prompt once (see the header for "the same"), sorted by time.

       Entries are taken IN THE ORDER GIVEN, so a copy earlier in the list
       wins:  pass the archive first, so a prompt it holds keeps its exact
       time and full session id, not the .md's time rounded to the minute."""
    kept, by_text = [], defaultdict(list)
    for e in entries:
        txt = e['prompt'].strip()
        t = _t(e['time'])
        dup = False
        for k in by_text[txt]:
            dt = abs((t - _t(k['time'])).total_seconds())
            if dt == 0 or (k['session'][:8] == e['session'][:8] and dt <= 120):
                dup = True
                break
        if not dup:
            kept.append(e)
            by_text[txt].append(e)
    return sorted(kept, key=lambda e: e['time'])


def is_interrupt(e):
    return e['prompt'].lstrip().startswith('[Request interrupted')


def write_archive(entries):
    tmp = ARCHIVE + '.tmp'
    with open(tmp, 'w') as f:
        for e in entries:
            f.write(json.dumps({k: e[k] for k in ('time', 'session', 'prompt', 'source')})
                    + '\n')
    os.replace(tmp, ARCHIVE)


def _fence(txt):
    '''A code fence longer than any run of backticks in txt.'''
    n = max([3] + [len(r) + 1 for r in re.findall(r'`{3,}', txt)])
    return '`' * n


def write_history(entries, notes):
    typed = [e for e in entries if not is_interrupt(e)]
    days = sorted({e['time'][:10] for e in entries})
    sessions = {e['session'][:8] for e in entries}
    L = ['# Prompts to Claude Code on IKBT', '',
         f'{len(entries)} entries ({len(typed)} typed prompts, '
         f'{len(entries) - len(typed)} interrupts), {days[0]} to {days[-1]}, '
         f'across {len(sessions)} sessions.  All times UTC.', '',
         'Written by `python3 -m scripts.prompt_history` from '
         '`IKdocs/prompt_log.jsonl`;  edit only the section *Notes*.  No prompts '
         'survive from about 2026-10-04 to 2026-11-17:  Claude Code had deleted '
         'those transcripts before they were copied here.', '',
         '## By week', '',
         '| week of | active days | typed prompts | interrupts |',
         '|---|---|---|---|']
    weeks = defaultdict(list)
    for e in entries:
        d = _t(e['time']).date()
        weeks[d - timedelta(days=d.weekday())].append(e)
    for w in sorted(weeks):
        es = weeks[w]
        n_int = sum(is_interrupt(e) for e in es)
        L.append(f'| {w} | {len({e["time"][:10] for e in es})} | {len(es) - n_int} | {n_int} |')
    L += ['', '']
    out = '\n'.join(L) + '\n' + notes + '---\n## The log\n'
    day = None
    for e in entries:
        if e['time'][:10] != day:
            day = e['time'][:10]
            out += f'\n### {day}\n\n'
        fence = _fence(e['prompt'])
        out += (f'\n**{e["time"][11:16]} UTC · session {e["session"][:8]}**\n\n'
                f'{fence}\n{e["prompt"].rstrip()}\n{fence}\n\n')
    tmp = HISTORY + '.tmp'
    with open(tmp, 'w') as f:
        f.write(out)
    os.replace(tmp, HISTORY)


def main():
    archive = read_archive()
    entries = merge(archive + read_transcripts() + read_history_md())
    new = len(entries) - len(merge(archive))
    notes = hand_notes()
    write_archive(entries)
    write_history(entries, notes)
    src = Counter(e['source'] for e in entries)
    _say(f'{len(entries)} prompts in {os.path.relpath(ARCHIVE, ROOT)} ({new} new);  '
         + ', '.join(f'{n} from {s}' for s, n in sorted(src.items())))
    _say(f'wrote {os.path.relpath(HISTORY, ROOT)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
