import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch
from zipfile import ZipFile

import upload_tests as upload


class TestUpload(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.files = []
        for i in range(4):
            path = self.root / f"capture-20261011-101010-00000{i}.zip"
            with ZipFile(path, "w") as archive:
                for name in upload.REQUIRED:
                    archive.writestr(name, str(i))
            self.files.append(path)
        (self.root / "unrelated.zip").touch()

    def test_selection(self):
        for answer, expected in [("", self.files[-3:]), ("1, 3", self.files[::2]), ("q", [])]:
            with patch("builtins.input", return_value=answer):
                self.assertEqual(upload.choose(self.root), expected)
        with patch("builtins.input", return_value="0"), self.assertRaises(ValueError):
            upload.choose(self.root)

    def test_unexpected_file_rejected(self):
        with ZipFile(self.files[0], "a") as archive:
            archive.writestr("private.txt", "unrelated")
        with self.assertRaises(ValueError):
            upload.validate(self.files[0])

    @unittest.skipUnless(shutil.which("git"), "Requires Git")
    @patch.dict(os.environ, GIT_AUTHOR_NAME="Test", GIT_COMMITTER_NAME="Test",
                GIT_AUTHOR_EMAIL="test@example.org", GIT_COMMITTER_EMAIL="test@example.org")
    def test_local_push_retry_and_conflict(self):
        def git(*args):
            return subprocess.check_output(["git", *args], cwd=self.root, text=True).strip()

        git("init", "--bare", "-b", "main", "remote.git")
        git("init", "-b", "main", "seed")
        git("-C", "seed", "commit", "--allow-empty", "-m", "Initial")
        git("-C", "seed", "push", "../remote.git", "main")
        with patch.object(upload, "REPO", (self.root / "remote").as_uri()):
            upload.publish(self.files[1:])
            head = git("-C", "remote.git", "rev-parse", "main")
            paths = git("-C", "remote.git", "ls-tree", "-r", "--name-only", head)
            self.assertEqual(paths.splitlines(), ["tests/milestone1testset1/"+f.name for f in self.files[1:]])
            upload.publish(self.files[1:])
            self.files[1].write_bytes(b"changed")
            with self.assertRaises(ValueError):
                upload.publish(self.files[:2])
            self.assertEqual(head, git("-C", "remote.git", "rev-parse", "main"))
