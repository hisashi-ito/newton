# Proxy coupling: under-relaxed feedback needs a heavier proxy

This note belongs to a personal fork. It records an analysis of
`SolverCoupledProxy` and a small opt-in change (`mass_scale="auto"`). It is not
a pull request against upstream.

Scope: a rigid-body source solver (for example MuJoCo) drives proxy bodies in a
VBD destination solve, lagged mode, fixed relaxation. Checked against Newton
1.6.1 and `main` at `b3528c6c` (1.9.0.dev0).

## What the code does

Three pieces of the proxy step matter here.

1. **Pose sync is turned into a velocity.** When the source pose is written to
   a proxy body, VBD does not accept the new pose. It restores the pose it
   ended the previous step with and adds `(x_source - x_proxy) / dt` to the
   proxy velocity (`_update_vbd_body_input_state_kernel` in
   `solvers/vbd/vbd_coupling_kernels.py`). A proxy that is held back by a
   contact therefore keeps its own position, and the position error shows up
   as inertia: the proxy is pulled toward the source by an effective spring of
   stiffness

       K = mass_scale * m_eff / dt**2

   where `m_eff` is the effective mass taken from the source solver.

2. **Feedback is the contact force at the end pose.** VBD returns the explicit
   body-particle contact force evaluated at the end of the step
   (`coupling_harvest_proxy_wrenches` in `solvers/vbd/solver_vbd.py`), not the
   momentum change of the proxy. With a converged solve the two agree, and the
   harvested force satisfies `F_new + F_prev = K * (x_source - x_proxy)`.

3. **Relaxation low-passes the whole force.**
   `F <- proxy_relaxation * F_new + (1 - proxy_relaxation) * F`
   (`blend_proxy_forces_kernel`).

Measured in a full scene with `mass_scale=10`, the unrelaxed force per step
tracked `K * gap` with a slope within 15 % of `mass_scale * m_eff / dt**2` and a
correlation of about 0.9, so the spring picture is quantitatively right.

## Why small relaxation alone is not enough

`proxy_relaxation=1` is unstable for a stiff, position-controlled source in
contact with a constrained deformable, so in practice the relaxation has to be
lowered a lot (0.02 in our case). That removes the instability, but it also
slows the feedback down: of the spring force `K * gap`, only the fraction
`proxy_relaxation` reaches the source in the step in which the gap opens. The
stiffness the source feels immediately is

    K_now = proxy_relaxation * mass_scale * m_eff / dt**2

A source body that approaches a contact at speed `v` is stopped by that
stiffness after roughly

    overshoot ~ v * sqrt(m_eff / K_now) = v * dt / sqrt(proxy_relaxation * mass_scale)

With `dt = 1/240 s`, `v = 0.2 m/s`:

| proxy_relaxation | mass_scale | product | overshoot |
|---|---|---|---|
| 0.02 | 1 | 0.02 | 5.9 mm |
| 0.02 | 10 | 0.2 | 1.9 mm |
| 0.02 | 100 | 2 | 0.6 mm |
| 1 | 1 | 1 | 0.8 mm |

With `mass_scale=1` the source body runs several millimetres past the surface
of a thin cloth while the proxy stays outside it. The relaxed force keeps
integrating for `1 / proxy_relaxation` steps, reaches a multiple of the
steady contact force, and throws the source body back. Seen from outside this
is a low-frequency chatter of the gripper and, in bad cases, divergence. The
recorded gap between source body and proxy grew to 5 mm over about ten steps
before each such event, in line with the estimate above, and stayed below
1.5 mm with `mass_scale=10`.

Raising `mass_scale` restores the immediate stiffness that the relaxation took
away. The steady-state contact force does not depend on `mass_scale`.

## What did not help

- **More VBD iterations.** Going from 10 to 40 iterations did not reduce the
  chatter in the full scene, so it is not a convergence problem of the
  destination solve.
- **Momentum-based harvest.** Replacing the contact-force harvest by the proxy
  momentum change also returns proxy-proxy and proxy-static contact forces to
  the source, which made things worse. This is the reason VBD overrides the
  default harvest, and that choice looks right.
- **Clamping the returned force.** A clamp above the steady contact force
  removes the divergence but only treats the symptom.
- **Larger relaxation with a heavier proxy.** `proxy_relaxation >= 0.1` was
  rough or unstable regardless of `mass_scale`. Small relaxation and a heavy
  proxy are both needed; they do different jobs.

## A separate pitfall: obstacles only one solver knows about

If a static shape exists in the destination solve but the source solver does
not collide with it, the proxy is stopped there by a proxy-static rigid
contact. That contact force is deliberately not fed back, so the source body
keeps moving, the gap grows without bound, and the pose-to-velocity conversion
slams the proxy into whatever is in between. Give both solvers the same static
obstacles, or filter the pair in the destination solve.

## The change in this fork

`SolverCoupledProxy.Proxy(mass_scale="auto")` sets

    mass_scale = max(1, 0.5 / proxy_relaxation)

(`proxy_relaxation_min` in `"aitken"` mode). The default stays `1.0`.

This is a convenience, not a fix of the mechanism, and it is not better than a
hand-picked value. On 64 trials, `proxy_relaxation=0.02` gave no chatter with
`mass_scale=10`, 3 chattering trials with the automatic value of 25, and 6 with
`proxy_relaxation=0.005, mass_scale=100`; the success rate was highest with
`mass_scale=10`. The product is a rough guide only: a proxy that is too light
chatters, but heavier is not monotonically better. Do not use it when the destination solve contains heavy bodies that
should push the source back: a heavier proxy exchanges more momentum with them
than the real body would.

## What a real fix would look like

The relaxation is there to tame the alternating, noisy part of the harvested
force. It should not delay the part that simply encodes "the source has moved
past the proxy". A cleaner scheme would split the feedback:

- return the gap-proportional part immediately, with a stiffness bounded by the
  source effective mass (`<= m_eff / dt**2`, so the explicit hand-off stays
  stable), and
- relax only the remainder.

That would make the result independent of `mass_scale` for this failure mode.
It is a design change to the coupling and has not been attempted here.
