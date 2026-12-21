"""The sources parse on every Python the package supports, not only on the developer's one.

Python 3.12 accepts f-strings that older versions refuse as a syntax error (the f-string's own quote, a backslash
or a comment inside the braces). One such line keeps the whole GUI from starting on Ubuntu 22.04 (Python 3.10).
"""
from __future__ import annotations

import io
import sys
import tokenize
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
SOURCES = sorted((ROOT / 'mobipick_gui').rglob('*.py'))


def _newer_fstring_lines(source: str) -> list[int]:
    """Lines whose f-strings need Python 3.12; found by the tokens only Python 3.12 and later produce."""
    lines = []
    open_quotes = []  # the quotes of the f-strings around the current token
    for token in tokenize.generate_tokens(io.StringIO(source).readline):
        name = tokenize.tok_name[token.type]
        if name in ('STRING', 'FSTRING_START') and open_quotes:
            quote = token.string.lstrip('rRbBfFuU')
            if any(quote.startswith(outer) for outer in open_quotes) or '\\' in token.string:
                lines.append(token.start[0])
        elif name == 'COMMENT' and open_quotes:
            lines.append(token.start[0])
        if name == 'FSTRING_START':
            open_quotes.append(token.string.lstrip('rRfF'))
        elif name == 'FSTRING_END':
            open_quotes.pop()
        elif name == 'FSTRING_MIDDLE' and len(open_quotes) > 1 and '\\' in token.line[token.start[1]:token.end[1]]:
            lines.append(token.start[0])
    return lines


def test_sources_parse_on_older_python():
    assert SOURCES
    problems = []
    for path in SOURCES:
        source = path.read_text(encoding='utf-8')
        compile(source, str(path), 'exec')
        problems += [f'{path.relative_to(ROOT)}:{line}' for line in _newer_fstring_lines(source)]
    assert not problems, 'f-strings that need Python 3.12: ' + ', '.join(problems)


@pytest.mark.skipif(sys.version_info < (3, 12), reason='older Python refuses these f-strings itself')
@pytest.mark.parametrize('source, found', [
    ("""x = f'{", ".join(f"{r["value"]}" for r in y)}'\n""", True),
    ("""x = f'{y['a']}'\n""", True),
    ("""x = f'{"\\n".join(y)}'\n""", True),
    ("""x = f'{y["a"]} it\\'s'\n""", False),
    ("""x = f'{", ".join(y)}'\n""", False),
])
def test_the_check_finds_newer_fstrings(source, found):
    assert bool(_newer_fstring_lines(source)) is found
