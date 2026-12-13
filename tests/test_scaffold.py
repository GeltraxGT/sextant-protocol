import os, unittest
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
class Scaffold(unittest.TestCase):
    def test_contract(self):
        self.assertTrue(os.path.exists(os.path.join(ROOT, "CONTRACT.md")))
    def test_license(self):
        self.assertTrue(os.path.exists(os.path.join(ROOT, "LICENSE")))
if __name__ == "__main__":
    unittest.main()
