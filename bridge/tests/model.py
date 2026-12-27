"""Asimov 1's MuJoCo model is fetched (`MESHES=1 sh scripts/fetch-asimov-1.sh`), never committed:
the tests that build the bridge skip without it, saying so."""
import pytest

from bridge.sim import MODEL_XML

# the XML names its STL meshes (meshdir="../meshes"), and does not compile without them
HAVE_MODEL = MODEL_XML.exists() and (MODEL_XML.parent.parent / "meshes" / "pelvis_link.STL").exists()
needs_model = pytest.mark.skipif(not HAVE_MODEL, reason="no Asimov 1 model: MESHES=1 sh scripts/fetch-asimov-1.sh")
