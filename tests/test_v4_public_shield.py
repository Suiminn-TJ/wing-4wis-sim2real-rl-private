import numpy as np
import pytest

from wing_mj.v3.route import Public, body
from wing_mj.v4.abi import ChassisPolicyABI
from wing_mj.v4.control import CRUISE, CRAB, OMNI
from wing_mj.v4.route import heldout_fixture, HOLDOUT_SEEDS
from wing_mj.v4.shield import PredictiveShield, SensorReceipt, braking_distance


def public(pose, speed=0., mode=1):
    return Public(np.array(pose), np.array([speed,0.,0.]), np.zeros(4), np.zeros(4), mode)


def test_braking_distance_charges_packet_age_and_outbound_delay():
    assert braking_distance(.5,.16,.30) == pytest.approx(.5*.16+.5**2/(2*.30*9.81))
    shield = PredictiveShield(lambda q: .18-q[0])
    packet = public([0.,0.,0.],.40)
    command = np.array([.4,0.,0.])
    assert not shield.limit(packet,command,SensorReceipt(.75,1.,.18)).any()
    assert not shield.limit(packet,command,SensorReceipt(1.01,1.,.18)).any()
    fast = shield.limit(packet,command,SensorReceipt(.920,1.,.18))
    slow = shield.limit(packet,command,SensorReceipt(.990,1.,.18))
    np.testing.assert_allclose(fast,slow)
    assert not slow.any()  # coasting + stopping exceeds 111 mm spare


def test_abi_orders_a_rotation_from_samples_and_is_rigid_motion_invariant():
    scene = heldout_fixture("W4",HOLDOUT_SEEDS[0])
    rotated = scene.transformed(.73,[14.,-23.])
    a = ChassisPolicyABI(scene.knots,scene.deck,scene.obstacles)
    b = ChassisPolicyABI(rotated.knots,rotated.deck,rotated.obstacles)
    for k in range(len(scene.knots)-1):
        p,q = public(scene.knots[k]),public(rotated.knots[k])
        a.update(p)
        b.update(q)
        np.testing.assert_array_equal(a.mask(p),b.mask(q))
        np.testing.assert_allclose(a.actor(p,[]),b.actor(q,[]),atol=2.e-6)
    assert a.interval == b.interval and a.interval > 0


def test_terminal_alignment_is_shared_and_can_be_ablated():
    scene = heldout_fixture("W3", HOLDOUT_SEEDS[-1])
    enabled = ChassisPolicyABI(scene.knots,scene.deck,scene.obstacles)
    disabled = ChassisPolicyABI(scene.knots,scene.deck,scene.obstacles,center_terminal=False)
    for knot in scene.knots[:-1]:
        enabled.update(public(knot))
        disabled.update(public(knot))
    p = public(scene.knots[-2])
    assert enabled.centering and not disabled.centering
    for requested in (CRUISE,CRAB,OMNI):
        assert enabled.authorize(p,requested,hold_if_masked=True)==OMNI
    assert disabled.mask(p).sum() > enabled.mask(p).sum()


def test_p4_inward_target_preserves_registered_disk_and_increases_post_gap():
    from wing_mj.h16_bridge import LocalSession
    from gate_b.plant import post_turn_target
    from gate_scene.geometry import route,obstacle,WingSurface
    import math

    original=route(-30)[3]
    target=post_turn_target(original,obstacle(-30))
    assert math.dist(original,target)<.03
    surface=WingSurface()
    observed_yaw=math.radians(-32)
    before=surface.clearance(*original,observed_yaw,-30)["obstacle_m"]
    after=surface.clearance(*target,observed_yaw,-30)["obstacle_m"]
    assert before < .055 and after > .075


def test_scan_survey_cannot_authorize_a_measured_hazard():
    from wing_mj.v4.shield import scan_command

    class Partial:
        last=.94
        obstacle=0

        def sweep(self, *args, **kwargs):
            return dict(authorized=False,observable=False,reason="unknown_hull",
                        obstacle_cells=self.obstacle,drop_cells=0,occluded_cells=0,
                        hull_known=4,support_known=9)

    grid=Partial()
    request=(.4,0.,0.)
    clear=scan_command(grid,1.,(0.,0.,0.),request,(0.,0.,0.),(0,0),
                       surveyed_gap=lambda _pose:.70)
    np.testing.assert_allclose(clear,request)
    grid.obstacle=1
    blocked=scan_command(grid,1.,(0.,0.,0.),request,(0.,0.,0.),(0,0),
                         surveyed_gap=lambda _pose:.70)
    assert not blocked.any()

    grid.obstacle=0
    gate=(.031,0.,0.)
    surveyed=lambda _pose:.061
    np.testing.assert_allclose(scan_command(grid,1.,(0.,0.,0.),gate,(0.,0.,0.),(0,0),
                                            surveyed_gap=surveyed),gate)
    assert not scan_command(grid,1.,(0.,0.,0.),gate,(0.,0.,0.),(0,0),
                            surveyed_gap=surveyed,allow_probe=False).any()


def test_p4_public_pose_disagreement_keeps_the_less_favorable_radial_estimate():
    from wing_mj.h16_bridge import LocalSession
    from gate_b.plant import post_tracking_position, post_turn_target
    from gate_scene.geometry import obstacle, route
    import math

    p4,post=route(-30)[3],obstacle(-30)
    nav=(-37.252948,-92.463349)
    wheel=(-37.221890,-92.518814)
    corrected=post_tracking_position(nav,wheel,p4,post)
    outward=np.array(p4)-post[:2]
    tangent=outward[::-1]*[-1,1]
    np.testing.assert_allclose((np.array(corrected)-nav)@tangent,0.,atol=1.e-10)
    np.testing.assert_allclose((np.array(corrected)-wheel)@outward,0.,atol=1.e-10)
    goal=post_turn_target(p4,post)
    assert math.dist(nav,goal)<.018 and math.dist(corrected,goal)>.018


    # The other recorded failure was safely outside the original disk but
    # inside the new control deadband. Both steering and capture use that target.
    nav=(-37.279183,-92.466549)
    wheel=(-37.247734,-92.522600)
    corrected=post_tracking_position(nav,wheel,p4,post)
    assert math.dist(corrected,p4)>.030
    assert math.dist(corrected,goal)<.017


def test_shared_shield_can_accept_a_certified_reverse_arc_instead_of_direct_tracking():
    from wing_mj.v4.control import HOLD, TURN_RADIUS

    scene=heldout_fixture("W4",HOLDOUT_SEEDS[0])
    abi=ChassisPolicyABI(scene.knots,scene.deck,scene.obstacles)
    abi.update(public(scene.knots[1]))
    sample=public(scene.knots[1])
    assert abi.authorize(sample,CRUISE,hold_if_masked=True)==HOLD
    assert abi.authorize(sample,CRUISE,hold_if_masked=True,planned_cruise=True)==CRUISE
    reverse=abi.command(sample,CRUISE,observed_s=.9,now=1.,
                        maneuver=lambda *_: np.array([-.09,0.,.60]))
    assert reverse[0]<0. and abs(reverse[2])<=abs(reverse[0])/TURN_RADIUS+1.e-8
    lateral=abi.command(sample,CRUISE,observed_s=.9,now=1.,
                        maneuver=lambda *_: np.array([0.,.09,0.]))
    assert not lateral.any()



def test_legacy_p5_run_in_keeps_the_signed_goal_and_capture_reserve():
    from wing_mj.h16_bridge import LocalSession
    from gate_b.plant import Plant
    from gate_b.onboard_pose import P5_CONTROL_M
    from gate_scene.geometry import route

    a=object.__new__(Plant)
    a.fast_envelope=None
    a.full_patrol=True
    a.leg=4
    a.points=route(-30)
    p5=np.array(a.points[-1])
    terminal=np.array(a.transit_goal())
    shift=terminal-p5
    signed=np.array(a.points[-1])-a.points[-2]
    assert shift@signed > 0.
    assert np.linalg.norm(shift)+P5_CONTROL_M < .050
    np.testing.assert_allclose(a.points[-1],p5)
    a.full_patrol=False
    np.testing.assert_allclose(a.transit_goal(),p5)



def test_narrow_entry_refines_clearance_sweep_without_lowering_clearance():
    # A straight support strip with 71 mm nominal clearance at its entrance.
    deck=np.array([[-.5,-.276],[2.,-.276],[2.,.276],[-.5,.276]])
    edges=np.stack((deck,np.roll(deck,-1,axis=0)),axis=1)
    abi=ChassisPolicyABI([(0.,0.,0.),(1.4,0.,0.)],edges)
    assert abi.shield.refine_close
    ordinary=PredictiveShield(abi.clearance)
    q=np.array([0.,0.,0.])
    u=np.array([.13,0.,0.])
    old=list(ordinary._profile(q,u,.16))
    refined=list(abi.shield._profile(q,u,.16))
    assert len(refined)>len(old)
    assert max(pad for _,pad in refined)<.0004
    assert abi.shield.gap==ordinary.gap==.069
    assert abi.shield.limit(public(q),u,SensorReceipt(.90,1.,.071))[0]>.10



def test_narrow_rotation_exit_is_aligned_through_shared_execution():
    from wing_mj.v4.control import SPIN,narrow_turn_exits

    fixture=heldout_fixture("W4",HOLDOUT_SEEDS[-1])
    (exit_interval,margin),=narrow_turn_exits(fixture).items()
    assert not fixture.travel[exit_interval-1]
    abi=ChassisPolicyABI(fixture.knots,fixture.deck,fixture.obstacles,center_terminal=False)
    for pose in fixture.knots[:exit_interval+1]:
        abi.update(public(pose))
    p=public(fixture.knots[exit_interval])
    assert not abi.terminal and abi.centering_margin==pytest.approx(margin)
    for option in (CRUISE,CRAB,OMNI,SPIN):
        assert abi.authorize(p,option,hold_if_masked=True)==OMNI
