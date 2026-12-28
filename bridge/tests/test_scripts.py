"""The duck's sbc-emu scripts (scripts/run-duck-lockstep.sh types them on the duck's console).

sbc-emu's script types a \\n as Enter and a \\t as Tab, so a line with one splits where it is
typed; run-duck-lockstep.sh refuses to start with one. Its check, on every line it would type.
"""

from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parents[2] / "scripts"


@pytest.mark.parametrize("name", ["duck-console.txt", "duck-live.txt", "duck-wifi.txt", "duck-pad.sh"])
def test_no_typed_line_has_a_backslash_n_or_t(name):
    for n, line in enumerate((SCRIPTS / name).read_text().splitlines(), 1):
        if line.lstrip().startswith("#"):
            continue
        assert "\\n" not in line and "\\t" not in line, f"{name}:{n}: {line[:80]}"
