import tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import json,io,contextlib
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "helpers"))
import hope_collect_cleanup as c

class Collect(unittest.TestCase):
 def setUp(self):
    d=tempfile.TemporaryDirectory()
    self.addCleanup(d.cleanup)
    self.b=Path(d.name)
    self.sid='model21800_20261118T000003Z'
    self.root=self.b/self.sid/'mdu'
    rec=self.root/'real/attempt_001/sim2real/recordings/record_20260101T000000_abcd'
    rec.mkdir(parents=True)
    self.csv=rec/'runner_trace.csv'
    self.csv.write_text('sample')
    self.meta=rec/'config.json'
    self.meta.write_text('{}')
 def transmit(self,ack,stopped=None):
    # Substitute the test volume for the production filesystem device check.
    with patch.object(c,'ROOT',self.b),patch.object(Path,'is_mount',return_value=True),patch.object(c,'assert_stopped',side_effect=stopped),patch.object(c.sys,'stdin',io.StringIO(ack)),contextlib.redirect_stdout(io.StringIO()),patch.object(c,'Path',side_effect=lambda p:self.b if p=='/agibot' else Path(p)):
        c.remote(self.sid)
 def test_checksum_and_retry(self):
    name=self.csv.relative_to(self.root).as_posix()
    c.verify_local(self.root,{name:c.digest(self.csv)[0]})
    self.transmit('verified\n')
    self.assertFalse(self.csv.exists())
    self.assertTrue(self.meta.is_file())
    self.transmit('verified\n')
 def test_no_ack_keeps_source(self):
    self.transmit('')
    self.assertTrue(self.csv.exists())
 def test_checksum_rejects_missing_or_changed_copy(self):
    name=self.csv.relative_to(self.root).as_posix()
    with self.assertRaises(ValueError): c.verify_local(self.root,{name:'0'*64})
    with self.assertRaises(OSError): c.verify_local(self.root,{name.replace('runner_trace','policy_obs_actions'):'0'*64})
 def test_active_block(self):
    with self.assertRaises(ValueError): self.transmit('verified\n',ValueError('still running'))
    self.assertTrue(self.csv.exists())
 def test_incomplete_collect(self):
    (self.root.parent/'collection_status.txt').write_text(f'session_id={self.sid}\nhdu_remote_logs=0\nmdu_remote_logs=1\n')
    self.assertFalse(c.collected(self.root.parent,self.sid))
 def test_symlink_rejected(self):
    self.csv.unlink()
    self.csv.symlink_to(self.meta)
    with self.assertRaises(ValueError): c.files(self.root)
if __name__ == "__main__":
    unittest.main()
