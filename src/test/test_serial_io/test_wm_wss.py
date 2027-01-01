import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


SRC = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SRC / "python"))

import wm_wss_password  # noqa: E402


class WmWssPasswordTest(unittest.TestCase):
    def test_binding_phrase_becomes_default_password(self):
        phrase = wm_wss_password.binding_phrase('-DMY_BINDING_PHRASE="my model, 2025"')
        self.assertEqual("my model, 2025", phrase)
        flag = wm_wss_password.default_password_flag(phrase)
        self.assertEqual(phrase, "".join(chr(int(c)) for c in flag.split("=")[1].split(",")))

    def test_unusable_phrases(self):
        for phrase in (None, "", "x" * 7, "x" * 33, "umlaut ä in phrase"):
            self.assertIsNone(wm_wss_password.default_password_flag(phrase), phrase)


@unittest.skipUnless(shutil.which("openssl"), "OpenSSL is required to check the certificate")
class WmWssCertificateTest(unittest.TestCase):
    def test_fixed_certificate_chain_and_constraints(self):
        header = (SRC / "lib" / "WmRxWebSocket" / "WmRxCertificate.h").read_text()
        pem = dict(re.findall(r'char (\w+)\[\] = R"PEM\((.*?)\)PEM"', header, re.DOTALL))
        with tempfile.TemporaryDirectory() as directory:
            for name, content in pem.items():
                Path(directory, name).write_text(content)

            def openssl(*args):
                return subprocess.run(["openssl", *args], cwd=directory, check=True,
                                      capture_output=True, text=True).stdout

            openssl("verify", "-CAfile", "Authority", "-purpose", "sslserver",
                    "-verify_ip", "10.0.0.1", "Certificate")
            # The shipped server key must belong to the certificate.
            self.assertEqual(openssl("x509", "-in", "Certificate", "-noout", "-pubkey"),
                             openssl("pkey", "-in", "PrivateKey", "-pubout"))
            constraints = openssl("x509", "-in", "Authority", "-noout", "-ext", "nameConstraints")
            self.assertIn("IP:10.0.0.1/255.255.255.255", constraints)
            self.assertIn("DNS:invalid", constraints)


if __name__ == "__main__":
    unittest.main()
