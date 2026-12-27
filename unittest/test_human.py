#!/usr/bin/env python

import unittest

import numpy as np
import pinocchio as pin

from example_robot_data.human import HumanLoader

SUBJECTS = [(None, None, "m"), (1.55, 52.0, "f"), (1.80, 75.0, "m"), (1.95, 98.0, "m")]
FINGERS = ("index", "middle", "ring", "pinky")


def load(height, weight, gender, hands):
    return HumanLoader(height, weight, gender, hands=hands).robot


class HumanWithHandsTestCase(unittest.TestCase):
    def test_no_hands_unless_asked(self):
        self.assertEqual(HumanLoader().robot.model.nq, 43)
        self.assertEqual(HumanLoader(hands=True).robot.model.nq, 83)

    def test_the_body_is_the_same_with_and_without_hands(self):
        """human_with_hands.urdf repeats human.urdf: they must not drift apart."""
        for subject in SUBJECTS:
            body, full = (load(*subject, hands=hands).model for hands in (False, True))
            for name in list(body.names)[1:]:
                with self.subTest(subject=subject, joint=name):
                    i, j = body.getJointId(name), full.getJointId(name)
                    self.assertTrue(full.existJointName(name))
                    self.assertEqual(
                        body.names[body.parents[i]], full.names[full.parents[j]]
                    )
                    self.assertTrue(
                        body.jointPlacements[i].isApprox(full.jointPlacements[j])
                    )
                    self.assertEqual(
                        body.joints[i].shortname(), full.joints[j].shortname()
                    )
                    for limits in ("lowerPositionLimit", "upperPositionLimit"):
                        a, b = body.joints[i], full.joints[j]
                        np.testing.assert_array_equal(
                            getattr(body, limits)[a.idx_q : a.idx_q + a.nq],
                            getattr(full, limits)[b.idx_q : b.idx_q + b.nq],
                        )
                    if not name.endswith("_wrist_X"):
                        self.assertTrue(body.inertias[i].isApprox(full.inertias[j]))

    def test_the_hand_is_as_long_as_the_body_model_says(self):
        """From the wrist to the middle fingertip, joint after joint, within 2 %:
        the fingers' proportions and the hand's length have different sources."""
        for height, weight, gender in SUBJECTS[1:]:
            model = load(height, weight, gender, hands=True).model
            data = model.createData()
            pin.framesForwardKinematics(model, data, pin.neutral(model))
            for side in ("left", "right"):
                chain = [f"{side}_wrist_X"] + [
                    f"{side}_middle_{joint}" for joint in ("mcp_Z", "pip_Z", "dip_Z")
                ]
                points = [data.oMi[model.getJointId(name)] for name in chain]
                points.append(data.oMf[model.getFrameId(f"{side}_middle_tip")])
                length = sum(
                    np.linalg.norm(b.translation - a.translation)
                    for a, b in zip(points, points[1:])
                )
                expected = (0.0989 if gender == "f" else 0.1014) * height
                self.assertLess(abs(length / expected - 1), 0.02)

    def test_the_hands_mirror_each_other(self):
        model = load(1.80, 75.0, "m", hands=True).model
        data = model.createData()
        rng = np.random.default_rng(0)
        q = pin.neutral(model)
        for name in model.names:
            if name.startswith("left_") and name.split("_")[1] in ("thumb", *FINGERS):
                left = model.joints[model.getJointId(name)].idx_q
                right = model.joints[
                    model.getJointId(name.replace("left", "right"))
                ].idx_q
                q[left] = q[right] = rng.uniform(
                    model.lowerPositionLimit[left], model.upperPositionLimit[left]
                )
        pin.framesForwardKinematics(model, data, q)
        for finger in ("thumb", *FINGERS):
            left, right = (
                data.oMi[model.getJointId(f"{side}_wrist_X")].actInv(
                    data.oMf[model.getFrameId(f"{side}_{finger}_tip")]
                )
                for side in ("left", "right")
            )
            np.testing.assert_allclose(
                left.translation, right.translation * [1, 1, -1], atol=1e-9
            )

    def test_flexion_closes_the_hand_and_abduction_spreads_it(self):
        model = load(1.80, 75.0, "m", hands=True).model
        data = model.createData()

        def tip(finger, **angles):
            q = pin.neutral(model)
            for joint, angle in angles.items():
                q[model.joints[model.getJointId(f"right_{finger}_{joint}")].idx_q] = (
                    angle
                )
            pin.framesForwardKinematics(model, data, q)
            wrist = data.oMi[model.getJointId("right_wrist_X")]
            return wrist.actInv(
                data.oMf[model.getFrameId(f"right_{finger}_tip")]
            ).translation

        for finger in FINGERS:
            # The hand's frame: X palmar, Y proximal, Z radial on the right hand.
            self.assertGreater(tip(finger, mcp_Z=0.5)[0], tip(finger)[0] + 0.02)
            self.assertLess(tip(finger, mcp_X=0.3)[2], tip(finger)[2] - 0.02)


if __name__ == "__main__":
    unittest.main()
