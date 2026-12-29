"""Lightweight KiCad 8/9/10 S-expression parser (single-line and multi-line agnostic)."""
from __future__ import annotations

import re


def parse(text: str) -> list:
    """Parse a KiCad S-expression string into nested Python lists of strings."""
    stack: list[list] = [[]]
    n = len(text)
    i = 0
    while i < n:
        ch = text[i]
        if ch.isspace():
            i += 1
        elif ch == "(":
            node: list = []
            stack[-1].append(node)
            stack.append(node)
            i += 1
        elif ch == ")":
            if len(stack) > 1:
                stack.pop()
            i += 1
        elif ch == '"':
            buf = []
            i += 1
            while i < n:
                c = text[i]
                if c == "\\" and i + 1 < n:
                    buf.append(text[i + 1])
                    i += 2
                elif c == '"':
                    i += 1
                    break
                else:
                    buf.append(c)
                    i += 1
            stack[-1].append("".join(buf))
        else:
            j = i
            while j < n and not text[j].isspace() and text[j] not in '()"':
                j += 1
            stack[-1].append(text[i:j])
            i = j
    return stack[0][0] if stack[0] else []


def find(node: list, head: str) -> list | None:
    """Return the first direct child list starting with `head`, or None."""
    for item in node:
        if isinstance(item, list) and item and item[0] == head:
            return item
    return None


def find_all(node: list, head: str) -> list[list]:
    """Return all direct child lists starting with `head`."""
    return [item for item in node if isinstance(item, list) and item and item[0] == head]


def iter_sexpr_blocks(text: str, head: str):
    """Yield balanced S-expression substrings starting with `(<head>` without parsing the entire file."""
    pat = re.compile(rf"\({re.escape(head)}(?=[\s)])")
    n = len(text)
    pos = 0
    while True:
        m = pat.search(text, pos)
        if not m:
            break
        start = m.start()
        depth = 0
        in_str = False
        esc = False
        i = start
        while i < n:
            ch = text[i]
            if in_str:
                if esc:
                    esc = False
                elif ch == "\\":
                    esc = True
                elif ch == '"':
                    in_str = False
            else:
                if ch == '"':
                    in_str = True
                elif ch == "(":
                    depth += 1
                elif ch == ")":
                    depth -= 1
                    if depth == 0:
                        yield text[start : i + 1]
                        pos = i + 1
                        break
            i += 1
        else:
            break
