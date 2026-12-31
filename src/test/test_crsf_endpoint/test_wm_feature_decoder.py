import re
import shutil
import subprocess
import unittest
from pathlib import Path


SRC = Path(__file__).resolve().parents[2]
HEADER = SRC / "include" / "WmFeatures.h"
DECODER = SRC.parent / "docs" / "wm-features.html"


class WmFeatureDecoderTest(unittest.TestCase):
    def test_decoder_mapping_matches_firmware(self):
        header = HEADER.read_text(encoding="utf-8")
        html = DECODER.read_text(encoding="utf-8")
        firmware = re.findall(r"=\s*1u\s*<<\s*(\d+),\s*//\s*(WM[A-Z0-9_]+)", header)
        decoder = re.findall(r'\[\s*(\d+),\s*"(WM[A-Z0-9_]+)"\s*,', html)
        self.assertEqual(firmware, decoder)
        doc = DECODER.with_name("WM-Features.adoc").read_text(encoding="utf-8")
        table = re.findall(r"^\| (\d+) \| `[0-9A-F]{8}` \| `(WM[A-Z0-9_]+)` \|", doc, re.MULTILINE)
        self.assertEqual(firmware, table)
        self.assertEqual(list(range(19)), [int(bit) for bit, _ in firmware])
        self.assertEqual(len(firmware), len({name for _, name in firmware}))

    @unittest.skipUnless(shutil.which("node"), "Node.js is required to exercise the decoder")
    def test_decoder_handles_valid_invalid_and_unknown_bits(self):
        html = DECODER.read_text(encoding="utf-8")
        script = re.search(r"<script>\s*(.*?)\s*</script>", html, re.DOTALL).group(1)
        harness = r"""
const assert = require("node:assert/strict");
const vm = require("node:vm");
class Element {
  constructor() { this.children = []; this._text = ""; this.value = ""; }
  set textContent(value) { this._text = value; this.children = []; }
  get textContent() { return this._text; }
  appendChild(child) { this.children.push(child); }
  addEventListener(event, callback) { this.callback = callback; }
}
const elements = Object.fromEntries(["mask", "error", "unknown", "features"].map(id => [id, new Element()]));
elements.mask.value = "0x00000903";
const document = { getElementById: id => elements[id], createElement: () => new Element() };
vm.runInNewContext(process.argv[1], {document});
assert.equal(elements.error.textContent, "");
assert.equal(elements.features.children.length, 19);
assert.deepEqual(elements.features.children.filter(row => row.className === "active").map(row => row.children[1].textContent),
                 ["WMEXTENSION", "WMCRSF_CHAN_EXT", "WMESCAPE32", "WMESPNOW"]);
assert.match(elements.unknown.textContent, /0x00000000$/);
elements.mask.value = "80000000";
elements.mask.callback();
assert.match(elements.unknown.textContent, /0x80000000$/);
assert.equal(elements.features.children.filter(row => row.className === "active").length, 0);
elements.mask.value = "0x100000000";
elements.mask.callback();
assert.notEqual(elements.error.textContent, "");
assert.equal(elements.features.children.length, 0);
assert.equal(elements.unknown.textContent, "");
elements.mask.value = "0X1";
elements.mask.callback();
assert.equal(elements.error.textContent, "");
assert.equal(elements.features.children.filter(row => row.className === "active").length, 1);
"""
        subprocess.run(["node", "-e", harness, script], check=True)


if __name__ == "__main__":
    unittest.main()
