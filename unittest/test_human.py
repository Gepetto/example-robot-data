#!/usr/bin/env python

import unittest
from itertools import pairwise

import numpy as np
import pinocchio as pin

from example_robot_data.human import HumanLoader

SUBJECTS = [(None, None, "m"), (1.55, 52.0, "f"), (1.80, 75.0, "m"), (1.95, 98.0, "m")]
FINGERS = ("index", "middle", "ring", "pinky")


def load(height, weight, gender, hands=False, toes=False):
    return HumanLoader(height, weight, gender, hands=hands, toes=toes).robot


class HumanTestCase(unittest.TestCase):
    def test_the_shoulders_are_as_far_below_the_neck_as_people_s_are(self):
        """0.090 of stature, +- 0.006, on 18 people measured by motion capture."""
        for height, weight, gender in SUBJECTS:
            model = load(height, weight, gender, hands=False).model
            clavicle, shoulder, neck = (
                model.jointPlacements[model.getJointId(name)].translation[1]
                for name in (
                    "left_clavicle_joint_X",
                    "left_shoulder_Z",
                    "middle_cervical_Z",
                )
            )
            below = (neck - clavicle - shoulder) / (height or 1.80)
            self.assertTrue(0.078 < below < 0.102, below)

    def test_each_part_of_the_trunk_has_its_centre_of_mass_inside_it(self):
        for height, weight, gender in SUBJECTS[1:]:
            model = load(height, weight, gender, hands=False).model
            for joint, end in (
                ("middle_lumbar_X", "middle_thoracic_Z"),
                ("middle_thoracic_Y", "middle_cervical_Z"),
            ):
                with self.subTest(gender=gender, height=height, joint=joint):
                    com = model.inertias[model.getJointId(joint)].lever[1]
                    top = model.jointPlacements[model.getJointId(end)].translation[1]
                    self.assertTrue(0 < com < top, (com, top))


class HumanWithToesTestCase(unittest.TestCase):
    def test_no_toes_unless_asked(self):
        for hands, nq in ((False, 43), (True, 83)):
            self.assertEqual(HumanLoader(hands=hands).robot.model.nq, nq)
            self.assertEqual(HumanLoader(hands=hands, toes=True).robot.model.nq, nq + 2)

    def test_the_rest_of_the_person_is_the_same(self):
        """The URDFs repeat each other: they must not drift apart."""
        for subject in SUBJECTS:
            for hands in (False, True):
                model, full = (
                    load(*subject, hands=hands, toes=toes).model
                    for toes in (False, True)
                )
                names = list(model.names)
                toes = ("left_mtp_Z", "right_mtp_Z")
                self.assertEqual(names, [n for n in full.names if n not in toes])
                for i, name in enumerate(names):
                    j = full.getJointId(name)
                    with self.subTest(subject=subject, hands=hands, joint=name):
                        self.assertEqual(
                            names[model.parents[i]], full.names[full.parents[j]]
                        )
                        self.assertTrue(
                            model.jointPlacements[i].isApprox(full.jointPlacements[j])
                        )
                        if not name.endswith("_ankle_X"):
                            self.assertTrue(
                                model.inertias[i].isApprox(full.inertias[j])
                            )

    def test_at_zero_the_foot_is_the_foot_without_toes(self):
        for subject in SUBJECTS[1:]:
            foot, full = (load(*subject, toes=toes).model for toes in (False, True))
            for side in ("left", "right"):
                i, j = (m.getJointId(f"{side}_ankle_X") for m in (foot, full))
                toes = full.getJointId(f"{side}_mtp_Z")
                self.assertEqual(full.parents[toes], j)
                whole = full.inertias[j] + full.jointPlacements[toes].act(
                    full.inertias[toes]
                )
                self.assertTrue(whole.isApprox(foot.inertias[i], 1e-9))

    def test_both_parts_of_the_foot_are_physical_at_every_size(self):
        for subject in SUBJECTS:
            model = load(*subject, toes=True).model
            for name in ("left_ankle_X", "right_ankle_X", "left_mtp_Z", "right_mtp_Z"):
                with self.subTest(subject=subject, joint=name):
                    inertia = model.inertias[model.getJointId(name)]
                    small, middle, large = np.linalg.eigvalsh(inertia.inertia)
                    self.assertGreater(inertia.mass, 0)
                    self.assertGreater(small, 0)
                    self.assertGreaterEqual(small + middle, large)

    def test_the_toes_go_up(self):
        """And their mesh starts at their joint, where the rest of the foot's ends."""
        for height, weight, gender in SUBJECTS:
            robot = load(height, weight, gender, toes=True)
            model, data = robot.model, robot.model.createData()
            length = (0.1447 if gender == "f" else 0.1497) * (height or 1.80)
            for side in ("left", "right"):
                foot, toes = (
                    next(
                        g
                        for g in robot.visual_model.geometryObjects
                        if g.name == f"{side}_{part}_0"
                    )
                    for part in ("foot", "toes")
                )
                joint = model.getJointId(f"{side}_mtp_Z")
                self.assertEqual(toes.parentJoint, joint)
                self.assertEqual(foot.parentJoint, model.parents[joint])
                np.testing.assert_allclose(foot.meshScale, length / 40.5, rtol=1e-4)
                np.testing.assert_allclose(toes.meshScale, length / 40.5, rtol=1e-4)
                q = pin.neutral(model)
                q[model.joints[joint].idx_q] = 0.5
                pin.forwardKinematics(model, data, q)
                ankle = data.oMi[model.parents[joint]]
                tip = ankle.actInv(data.oMi[joint].act(np.array([0.3 * length, 0, 0])))
                self.assertGreater(
                    tip[1], model.jointPlacements[joint].translation[1] + 0.02
                )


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

    def test_the_default_hands_are_those_of_the_default_person(self):
        """The hands written in the URDF are the loader's for 1.80 m and 75 kg."""
        urdf = load(None, None, "m", hands=True).model
        scaled = load(1.80, 75.0, "m", hands=True).model
        for i, name in enumerate(urdf.names):
            if "_wrist_X" in name or name.split("_")[-2:-1] in (
                ["cmc"],
                ["mcp"],
                ["pip"],
                ["dip"],
                ["ip"],
            ):
                with self.subTest(joint=name):
                    np.testing.assert_allclose(
                        urdf.jointPlacements[i].homogeneous,
                        scaled.jointPlacements[i].homogeneous,
                        atol=1e-6,
                    )
                    np.testing.assert_allclose(
                        urdf.inertias[i].matrix(),
                        scaled.inertias[i].matrix(),
                        atol=1e-6,
                    )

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
                    for a, b in pairwise(points)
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

    def test_the_fingers_weigh_part_of_the_hand(self):
        """The same hand's mass, now where the hand is: its centre of mass, open, is
        near the knuckles, and it moves with the fingers."""
        for height, weight, gender in SUBJECTS:
            height, weight = height or 1.80, weight or 75.0
            body, full = (
                load(height, weight, gender, hands=hands).model
                for hands in (False, True)
            )
            self.assertAlmostEqual(
                pin.computeTotalMass(body), pin.computeTotalMass(full), places=9
            )
            length = (0.0989 if gender == "f" else 0.1014) * height
            data = full.createData()
            q = pin.neutral(full)
            for side in ("left", "right"):
                wrist = full.getJointId(f"{side}_wrist_X")
                hand = body.inertias[body.getJointId(f"{side}_wrist_X")]
                pin.centerOfMass(full, data, q)
                self.assertAlmostEqual(data.mass[wrist], hand.mass, places=9)
                com = data.com[wrist]
                self.assertTrue(0.3 < -com[1] / length < 0.46, com / length)

    def test_every_inertia_is_physical_at_every_size(self):
        """test_inertia_validation sees the default size only."""
        for subject in SUBJECTS:
            model = load(*subject, hands=True).model
            for name in model.names:
                if name.split("_")[1:2] and name.split("_")[1] in ("thumb", *FINGERS):
                    inertia = model.inertias[model.getJointId(name)]
                    if name.endswith("cmc_Z") or (
                        name.endswith("mcp_Z") and "thumb" not in name
                    ):
                        self.assertEqual(inertia.mass, 0)  # its bone is the next's
                        continue
                    self.assertGreater(inertia.mass, 0)
                    small, middle, large = np.linalg.eigvalsh(inertia.inertia)
                    self.assertGreater(small, 0)
                    self.assertGreaterEqual(small + middle, large)

    def test_the_meshes_have_the_size_of_the_bones(self):
        for height, weight, gender in SUBJECTS:
            robot = load(height, weight, gender, hands=True)
            sizes = HumanLoader.get_dict_finger_sizes(height or 1.80, gender)
            meshes = {g.name: g for g in robot.visual_model.geometryObjects}
            self.assertEqual(len(meshes), len(robot.visual_model.geometryObjects))
            for name, size in sizes.items():
                mesh = meshes[f"{name}_0"]
                np.testing.assert_allclose(mesh.meshScale * 10, size, atol=2e-5)
                self.assertEqual(
                    mesh.parentJoint,
                    robot.model.frames[robot.model.getFrameId(name)].parentJoint,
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
