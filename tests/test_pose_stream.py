"""Verification regressions for the streamed pose monitor."""
from pathlib import Path
import sys
import time
import math
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"src/radscout_control/scripts"))
from pose_stream import PoseBuffer, PoseSample, HoldRecorder, quaternion_rpy
from build_standing import build_standing_world, POSE_TOPIC, POSE_FRAME, BODY_FRAME
import test_standing_source


class PoseStreamTests(unittest.TestCase):
    def test_odometry_plugin_is_optional_and_3d(self):
        helper=test_standing_source.StandingSourceTests()
        default=build_standing_world(helper.world(),helper.model())
        self.assertIsNone(default.find(".//plugin[@name='gz::sim::systems::OdometryPublisher']"))
        root=build_standing_world(helper.world(),helper.model(),pose_stream=True)
        plugin=root.find(".//plugin[@name='gz::sim::systems::OdometryPublisher']")
        self.assertEqual(plugin.findtext("odom_topic"),POSE_TOPIC)
        self.assertEqual(plugin.findtext("odom_frame"),POSE_FRAME)
        self.assertEqual(plugin.findtext("robot_base_frame"),BODY_FRAME)
        self.assertEqual(plugin.findtext("dimensions"),"3")
        self.assertEqual(plugin.findtext("odom_publish_frequency"),"50")

    def push(self,b,stamp=100,frame=POSE_FRAME,child=BODY_FRAME,receipt=None,publisher=None):
        b.ingest(stamp,frame,child,(.0322,0,.3594),(0,0,0,1),receipt=receipt,publisher=publisher)

    def test_quaternion_and_frames(self):
        self.assertAlmostEqual(quaternion_rpy((0,0,math.sin(.25),math.cos(.25)))[2],.5)
        with self.assertRaises(ValueError):
            quaternion_rpy((0,0,0,0))
        b=PoseBuffer(POSE_FRAME,BODY_FRAME)
        self.push(b)
        self.assertEqual(b.fresh().stamp_ns,100)
        self.push(b,200,frame="wrong_frame")
        with self.assertRaises(RuntimeError):
            b.fresh()

    def test_stale_duplicate_does_not_refresh(self):
        b=PoseBuffer(POSE_FRAME,BODY_FRAME)
        self.push(b,receipt=time.monotonic()-2)
        self.push(b)
        with self.assertRaises(RuntimeError):
            b.fresh(timeout=.01)
        self.push(b,stamp=200)
        self.assertEqual(b.fresh(previous=100).stamp_ns,200)
        with self.assertRaises(RuntimeError):
            b.fresh(previous=200,timeout=.01)

    def test_bounded_late_packet_is_discarded(self):
        b=PoseBuffer(POSE_FRAME,BODY_FRAME)
        self.push(b,stamp=1_000_000_000)
        accepted=b.fresh()
        self.push(b,stamp=980_000_000)
        self.assertEqual(b.fresh(),accepted)
        self.assertEqual(b.diagnostics()["late_pose_packets_discarded"],1)
        self.assertAlmostEqual(b.diagnostics()["max_pose_reorder_s"],.02)
        with self.assertRaises(RuntimeError):
            b.fresh(previous=accepted.stamp_ns,timeout=.01)
        self.push(b,stamp=1_020_000_000)
        self.assertEqual(b.fresh(previous=accepted.stamp_ns).stamp_ns,1_020_000_000)

    def test_backwards_stamp(self):
        b=PoseBuffer(POSE_FRAME,BODY_FRAME)
        self.push(b,stamp=2_000_000_000)
        self.push(b,stamp=1_000_000_000)
        with self.assertRaisesRegex(RuntimeError,"rollback"):
            b.fresh()

    def test_clock_agreement_and_delayed_clock(self):
        b=PoseBuffer(POSE_FRAME,BODY_FRAME)
        self.push(b,stamp=1_000_000_000)
        with self.assertRaises(RuntimeError):
            b.fresh(require_clock=True,timeout=.01)
        b.ingest_clock(1_020_000_000)
        self.assertEqual(b.fresh(require_clock=True).stamp_ns,1_000_000_000)
        b.ingest_clock(1_000_000_000)
        self.assertEqual(b.diagnostics()["late_clock_packets_discarded"],1)
        b.ingest_clock(2_000_000_000)
        with self.assertRaisesRegex(RuntimeError,"unsynchronised"):
            b.fresh(require_clock=True,timeout=.01)
        b.ingest_clock(0)
        with self.assertRaisesRegex(RuntimeError,"clock timestamp rollback"):
            b.fresh(require_clock=True)

    def test_publisher_identity_and_graph_failure(self):
        b=PoseBuffer(POSE_FRAME,BODY_FRAME)
        self.push(b,stamp=1_000_000_000,publisher=(1,2))
        self.push(b,stamp=1_020_000_000,publisher=(1,3))
        with self.assertRaisesRegex(RuntimeError,"publisher changed"):
            b.fresh()
        b=PoseBuffer(POSE_FRAME,BODY_FRAME)
        b.ingest_clock(1_000_000_000,publisher=(2,3))
        b.ingest_clock(1_020_000_000,publisher=(2,4))
        with self.assertRaisesRegex(RuntimeError,"clock publisher changed"):
            b.fresh()

    def test_late_packets_cannot_replenish_freshness(self):
        b=PoseBuffer(POSE_FRAME,BODY_FRAME)
        self.push(b,stamp=1_000_000_000,receipt=time.monotonic()-2)
        self.push(b,stamp=980_000_000)
        with self.assertRaisesRegex(RuntimeError,"stale"):
            b.fresh(timeout=.01)
        self.push(b,stamp=1_020_000_000)
        b.ingest_clock(1_020_000_000,receipt=time.monotonic()-2)
        b.ingest_clock(1_000_000_000)
        with self.assertRaisesRegex(RuntimeError,"stale"):
            b.fresh(require_clock=True,timeout=.01)

    def sample(self,seconds,xyz=(.0322,0,.3594),rpy=(0,0,0)):
        return PoseSample(round(seconds*1e9),xyz,rpy,time.monotonic())

    def test_ten_seconds_and_sampling(self):
        start=self.sample(1.)
        hold=HoldRecorder(start,1_000_000_000,start.xyz)
        for i in range(1,101):
            sample=self.sample(1+i*.1)
            hold.record(sample,sample.stamp_ns-5_000_000,0.)
        summary=hold.summary()
        self.assertEqual(summary["observations"],100)
        self.assertAlmostEqual(summary["duration_s"],10.)
        self.assertLessEqual(summary["max_pose_gap_s"],.100001)

    def test_original_5_952_second_gap_still_fails(self):
        start=self.sample(1.)
        hold=HoldRecorder(start,start.stamp_ns,start.xyz)
        next_pose=self.sample(6.952)
        with self.assertRaises(RuntimeError):
            hold.record(next_pose,next_pose.stamp_ns,0.)

    def test_joint_skew_and_drift_rejected(self):
        start=self.sample(1.)
        for s,stamp,error in [(self.sample(2.),1_500_000_000,0.),
                               (self.sample(2.,xyz=(.1,0,.3594)),2_000_000_000,0.),
                               (self.sample(2.),2_000_000_000,.2)]:
            with self.assertRaises(RuntimeError):
                HoldRecorder(start,start.stamp_ns,start.xyz).record(s,stamp,error)
