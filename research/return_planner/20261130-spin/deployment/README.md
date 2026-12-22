# HDU release transaction

The November 30 HDU archive places `rollout.py` beside its machine-specific `manifest.json`, original files and candidate files. The manifest records the SHA-256 identity of each controller, the MDU address, and an ordered list of file entries with the installed target, original and candidate paths and their SHA-256 values. The catalog is written last. Use the matched deployment archive for the particular machine.

The `check`, `install` and `rollback` actions check machine identity and the stopped HDU/MDU state. The two writing actions also take the hardware operation lock, verify file digests, and check policy availability. A failed post-write check restores the files present at entry.

Run `python3 -B test_rollout.py` from this directory to exercise installation, rollback, interrupted installation and rejection of independently modified files using temporary synthetic payloads.
