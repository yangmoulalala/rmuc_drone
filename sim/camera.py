"""Camera model + perception front-end simulation.

We do NOT render images or execute the real detector. Geometry, visibility and
feature noise approximate its output; they do not establish matching detector
statistics under lighting changes, blur, occlusion or false detections.

Outputs per frame:
    uv        gate centre, normalised to [-1,1] (right+, up+)
    area_px   projected area of the gate aperture  [px^2]
    aspect    |right-left| / |top-bottom|  of the projected quad  (1.0 = frontal)
    n_b       gate normal expressed in the body frame  (0 if quad not valid)
    quad_ok   4 corners visible -> full rectangle
    blob_ok   blob visible but corners not (far away, or partially out of view)
"""
from __future__ import annotations

import math

import torch


def rotation_matrices(tilt_deg: float, device, dtype):
    """R_bc: camera -> body, and t_bc: camera origin in body frame.

    Body frame is FLU (x forward, y left, z up).
    Camera frame is (x right, y down, z optical axis).
    The optical axis is body-x tilted UP by `tilt_deg`.
    """
    a = math.radians(tilt_deg)
    c, s = math.cos(a), math.sin(a)
    # columns are the camera axes expressed in the body frame.
    # FLU body, camera (right, down, optical).  A POSITIVE tilt_deg raises the
    # optical axis above body x -- that is what "up-tilt" means and that is how
    # the camera is mounted (at speed the nose pitches down, so an up-tilted
    # camera keeps the gate in frame).  The previous sign convention was a
    # DOWN-tilt despite the docstring, which put the gate near the top of the
    # image and left almost no vertical field of view for a level approach.
    x_cb = torch.tensor([0.0, -1.0, 0.0], device=device, dtype=dtype)
    y_cb = torch.tensor([s, 0.0, -c], device=device, dtype=dtype)
    z_cb = torch.tensor([c, 0.0, s], device=device, dtype=dtype)
    R_bc = torch.stack([x_cb, y_cb, z_cb], dim=1)   # (3,3)
    return R_bc


def project(p_b: torch.Tensor, q: torch.Tensor, pts_w: torch.Tensor, cam, R_bc) -> tuple:
    """world points -> pixels.

    p_b   (N,3)     q (N,4)     pts_w (N,K,3)
    returns u (N,K), v (N,K), depth (N,K)
    """
    # R^T applied to the world delta -> delta expressed in the body frame
    R = torch.einsum("nji,nkj->nki", _quat_to_R(q), (pts_w - p_b.unsqueeze(1)))
    t_bc = torch.stack(
        [torch.full_like(p_b[:, 0], cam.offset_x), torch.zeros_like(p_b[:, 0]),
         torch.full_like(p_b[:, 0], cam.offset_z)], dim=-1
    )
    Xb = R - t_bc.unsqueeze(1)                      # camera origin
    Xc = torch.einsum("ij,nkj->nki", R_bc.transpose(0, 1), Xb)   # body -> camera
    z = Xc[..., 2]
    zs = torch.where(z.abs() < 1e-6, torch.full_like(z, 1e-6), z)
    u = cam.f * Xc[..., 0] / zs + cam.width / 2.0
    v = cam.f * Xc[..., 1] / zs + cam.height / 2.0
    return u, v, z


def _quat_to_R(q):
    w, x, y, z = q.unbind(-1)
    n = (q * q).sum(-1).clamp_min(1e-9)
    s = 2.0 / n
    xx, yy, zz = x * x * s, y * y * s, z * z * s
    xy, xz, yz = x * y * s, x * z * s, y * z * s
    wx, wy, wz = w * x * s, w * y * s, w * z * s
    R = torch.stack(
        [1 - (yy + zz), xy - wz, xz + wy,
         xy + wz, 1 - (xx + zz), yz - wx,
         xz - wy, yz + wx, 1 - (xx + yy)], dim=-1)
    return R.reshape(q.shape[:-1] + (3, 3))


def _polygon_area(x: torch.Tensor, y: torch.Tensor) -> torch.Tensor:
    """shoelace, closed polygon, x/y (N,K)"""
    x2 = torch.roll(x, -1, dims=1)
    y2 = torch.roll(y, -1, dims=1)
    return 0.5 * (x * y2 - x2 * y).sum(1).abs()


class Perception:
    def __init__(self, params, device, dtype=torch.float32):
        self.p = params
        self.cam = params.cam
        self.g = params.gate
        self.device = device
        self.dtype = dtype
        self.R_bc = rotation_matrices(self.cam.tilt_deg, device, dtype)
        # master switch: set False to make perception noiseless everywhere.
        # Diagnostics need this; training must leave it True.
        self.noise = True

    def corners_world(self, p_G, R_G):
        """(N,3),(N,3,3) -> (N,4,3) corner positions, order (+u,+v) (-u,+v) (-u,-v) (+u,-v)"""
        u = R_G[:, :, 1]
        v = R_G[:, :, 2]
        hw, hh = self.g.width / 2, self.g.height / 2
        sgn = torch.tensor([[1.0, 1.0], [-1.0, 1.0], [-1.0, -1.0], [1.0, -1.0]],
                           device=p_G.device, dtype=p_G.dtype)
        return (p_G.unsqueeze(1)
                + sgn[None, :, 0:1] * hw * u.unsqueeze(1)
                + sgn[None, :, 1:2] * hh * v.unsqueeze(1))

    def observe(self, p_b, q, p_G, R_G, noise: bool = True):
        noise = noise and self.noise
        N = p_b.shape[0]
        dev, dt = p_b.device, p_b.dtype
        cam = self.cam
        # all detector thresholds / noise levels are specified in PROCESSING
        # pixels (ISP-downscaled image); convert to the sensor pixels used by
        # the projection.
        sc = cam.width / float(getattr(cam, "proc_width", cam.width))
        cw = self.corners_world(p_G, R_G)                   # (N,4,3)
        u, v, z = project(p_b, q, cw, cam, self.R_bc)       # (N,4)

        inside = (z > 0.05) & (u > 0) & (u < cam.width) & (v > 0) & (v < cam.height)
        corners_in = inside.all(dim=1)

        if noise:
            u = u + torch.randn_like(u) * cam.corner_px_noise * sc
            v = v + torch.randn_like(v) * cam.corner_px_noise * sc

        # centre: projection of the gate centre (blob centroid / quad fit)
        uc, vc, zc = project(p_b, q, p_G.unsqueeze(1), cam, self.R_bc)
        uc, vc, zc = uc[:, 0], vc[:, 0], zc[:, 0]
        if noise:
            uc = uc + torch.randn_like(uc) * cam.px_noise * sc
            vc = vc + torch.randn_like(vc) * cam.px_noise * sc

        # area of the projected aperture, clipped to the image (saturation)
        uu = u.clamp(0, cam.width)
        vv = v.clamp(0, cam.height)
        area = _polygon_area(uu, vv)

        uv = torch.stack([2 * uc / cam.width - 1.0,
                          1.0 - 2 * vc / cam.height], dim=-1)
        in_img = (uv.abs() < 1.0).all(dim=-1) & (zc > 0.05)
        if cam.observation_contract == 'lamp':
            # Match the calibrated onboard frontend's virtual training FoV,
            # even when physical RAW sensor dimensions are 4:3.
            uv = uv * uv.new_tensor([1., cam.height/(2*cam.f*0.4804207761)])
        min_area = (cam.min_blob_px * sc) ** 2 * 4.0
        blob_ok = in_img & (area > min_area)

        # aspect from edge midpoints (paper's definition)
        pt = torch.stack([uu, vv], -1)         # (N,4,2)
        m_r = 0.5 * (pt[:, 0] + pt[:, 3])
        m_l = 0.5 * (pt[:, 1] + pt[:, 2])
        m_t = 0.5 * (pt[:, 0] + pt[:, 1])
        m_b = 0.5 * (pt[:, 2] + pt[:, 3])
        du = (m_r - m_l).norm(dim=-1).clamp_min(1e-3)
        dv = (m_t - m_b).norm(dim=-1).clamp_min(1e-3)
        aspect = du / dv

        # A 4-edge fit (and hence a normal) needs the corners in view AND
        # enough pixels per edge.  At 15 m the gate is ~10 processing px wide:
        # only a blob centroid is available there, not a normal.
        w_proc = torch.minimum(du, dv).detach() / sc
        quad_ok = corners_in & (w_proc >= getattr(cam, "min_quad_px", 0.0))

        # range proxy from apparent area: A = (f*W/z)^2 for a frontal square
        z_est = cam.f * self.g.width / area.clamp_min(1e-3).sqrt()
        z_est = z_est.clamp(0.15, 30.0)

        # gate normal in the body frame (from the homography / PnP).  Its
        # accuracy degrades roughly as 1/apparent size.
        R = _quat_to_R(q)
        n_w = R_G[:, :, 0]
        n_b = torch.einsum("nji,nj->ni", R, n_w)
        if noise and getattr(cam, "n_noise_deg", 0.0) > 0:
            k = (getattr(cam, "n_ref_px", 60.0) / w_proc.clamp_min(1.0)).clamp(1.0, 10.0)
            sig = math.radians(cam.n_noise_deg) * k
            n_b = n_b + torch.randn_like(n_b) * sig.unsqueeze(-1)
            n_b = n_b / n_b.norm(dim=-1, keepdim=True).clamp_min(1e-6)

        if noise:
            drop = torch.rand(N, device=dev) < cam.dropout_prob
            blob_ok = blob_ok & ~drop
            quad_ok = quad_ok & ~drop

        # ranges with heavy multiplicative noise far away: at 15 m a 140 mm gate
        # is ~10 processing px wide, so the size-based range is nearly useless
        if noise:
            rel = (z_est / 15.0).clamp(0.2, 1.0)
            sigma = 0.05 + 0.45 * rel.detach()
            z_est = z_est * (1.0 + sigma * torch.randn_like(z_est))
            z_est = z_est.clamp(0.15, 30.0)

        return dict(uv=uv, area=area, aspect=aspect, n_b=n_b, quad_ok=quad_ok,
                    blob_ok=blob_ok, z_est=z_est, corners_px=pt, depth=zc)
