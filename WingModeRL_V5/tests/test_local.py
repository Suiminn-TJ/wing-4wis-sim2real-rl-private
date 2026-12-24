"""Constrain the local recent runs list to completed, per-run simulation folders."""
import tempfile
from pathlib import Path
from unittest import TestCase
from v5_server import history,personal_folder,HISTORY_NAME,recall
from common import write,sha
from v5_server import paired
import numpy as np


class Personal(TestCase):
    def test_web_and_cli_formats(self):
        for name in ("20261220-112233-72049a8d","20261220-010203-987649_V5-RL-41002"):
            self.assertTrue(HISTORY_NAME.fullmatch(name))
        for name in ("../input.json","x","20261220-112233-12345678/file","20261220-010203-987649_./a",""):
            self.assertFalse(HISTORY_NAME.fullmatch(name))
            with self.assertRaises(ValueError):recall(name)

    def test_missing_invalid_and_incomplete(self):
        with tempfile.TemporaryDirectory() as scratch:
            base=Path(scratch).resolve()
            name="20261220-112233-1234abcd"
            p=base/name
            p.mkdir()
            write(p/"metrics.json",dict(method="V5-OMNI",ok=0,seed=7,elapsed_s=1.1))
            write(p/"input.json",dict(label="例子",path=[[0,0],[0,1]]))
            write(p/"run.json",dict(profile_id="D2"))
            write(p/"scene.json",{})
            self.assertEqual(history(base),[])
            (p/"run.npz").touch()
            self.assertEqual(personal_folder(name,base),p)
            alias=base/"20261220-112233-1234abcf"
            alias.symlink_to(p,target_is_directory=True)
            self.assertIsNone(personal_folder(alias.name,base))
            rows=history(base)
            self.assertEqual(len(rows),1)
            self.assertEqual(rows[0]["profile"],"D2")
            self.assertEqual(rows[0]["points"],2)
            self.assertFalse(rows[0]["ok"])

    def test_personal_pairs_require_equal_route_state_and_controller_build(self):
        with tempfile.TemporaryDirectory() as scratch:
            base=Path(scratch).resolve()
            def trial(i,method,*,start=1.,yaw=20,build="v5",seed=701,mu=.6,pose=0.0):
                name=f"20261220-124500-{i:08x}"
                p=base/name
                p.mkdir()
                np.savez_compressed(p/"run.npz",initial=np.array([start,0.,0.]))
                write(p/"input.json",dict(label="同名",path=[[0,0],[0,1]],angle=yaw))
                write(p/"scene.json",{"ref":pose})
                write(p/"metrics.json",dict(method=method,ok=0,seed=seed,elapsed_s=1.,angles=[],
                      failure="timeout",released=False,arrow_count=0,arrows_passed=0,switches=1,
                      no_motion_s=.04,jerk_rms_m_s3=1.))
                write(p/"run.json",dict(tag=name,method=method,profile_id="D2",profile={"mu":mu},
                      seed=seed,engine_sha=build,trace_sha=sha(p/"run.npz")))
                return name
            root=trial(1,"V5-OMNI")
            trial(2,"V5-OPT")
            latest=trial(3,"V5-OPT")
            trial(4,"Omni",yaw=-20)
            trial(5,"Expert",mu=.5)
            trial(6,"P41001",build="old")
            trial(7,"V5-EQUAL",start=.998)
            trial(8,"P41002",seed=702)
            trial(9,"P41003",pose=.1)
            paired_rows=paired(root,base)["rows"]
            self.assertEqual([r["tag"] for r in paired_rows],[root,latest])
            self.assertIsNone(paired_rows[1]["rms"])
            (base/root/"run.npz").write_bytes(b"x")
            with self.assertRaises(ValueError):paired(root,base)
