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
    fx = cam.fx if cam.fx is not None else cam.f
    fy = cam.fy if cam.fy is not None else cam.f
    cx = cam.cx if cam.cx is not None else cam.width / 2.0
    cy = cam.cy if cam.cy is not None else cam.height / 2.0
    u = fx * Xc[..., 0] / zs + cx
    v = fy * Xc[..., 1] / zs + cy
    return u, v, z


def sensor_pixels(u, v, cam):
    """Undistorted pixels -> physical RAW pixels, for sensor visibility only."""
    if cam.distortion is None:
        return u, v
    x, y = (u-cam.cx)/cam.fx, (v-cam.cy)/cam.fy
    r2 = x*x+y*y
    k1, k2, p1, p2, k3 = cam.distortion
    radial = 1+r2*(k1+r2*(k2+r2*k3))
    xd = x*radial+2*p1*x*y+p2*(r2+2*x*x)
    yd = y*radial+p1*(r2+2*y*y)+2*p2*x*y
    return cam.fx*xd+cam.cx, cam.fy*yd+cam.cy


def lamp_range_from_corners(u, v, cam):
    """Runtime-equivalent slant range from the two vertical lamp spans.

    Lamp endpoints are ordered right-top, right-bottom, left-bottom, left-top.
    Production code obtains the same points from detector-quad edge midpoints;
    camera_model.c inverse-distorts them before taking this mean.
    """
    if cam.lamp_length is None:
        raise ValueError('lamp_length is not configured')
    fx = cam.fx if cam.fx is not None else cam.f
    fy = cam.fy if cam.fy is not None else cam.f
    cx = cam.cx if cam.cx is not None else cam.width/2
    cy = cam.cy if cam.cy is not None else cam.height/2
    lengths=[]
    centers=[]
    for top, bottom in ((0,1),(2,3)):
        ux=.5*(u[:,top]+u[:,bottom]); vx=.5*(v[:,top]+v[:,bottom])
        lengths.append(torch.sqrt(((u[:,top]-u[:,bottom])/fx)**2+
                                  ((v[:,top]-v[:,bottom])/fy)**2))
        centers.append(torch.stack(((ux-cx)/fx,(vx-cy)/fy),-1))
    # This is the same rectified diagonal-intersection ray at the board
    # centre for a planar rectangle; average edge centers reduce pixel noise.
    center=torch.stack(centers,1).mean(1)
    mean_length=torch.stack(lengths,1).mean(1).clamp_min(1e-6)
    depth=cam.lamp_length/mean_length
    return depth*torch.sqrt(1+(center*center).sum(-1))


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
        # Markov burst dropout state per env (lazy-allocated on observe)
        self._burst_drop: torch.Tensor | None = None
        self.realistic_range_gates: bool = True

    def corners_world(self, p_G, R_G):
        """(N,3),(N,3,3) -> (N,4,3) corner positions, order (+u,+v) (-u,+v) (-u,-v) (+u,-v)"""
        u = R_G[:, :, 1]
        v = R_G[:, :, 2]
        target_width = self.cam.target_width if self.cam.target_width is not None else self.g.width
        target_height = self.cam.target_height if self.cam.target_height is not None else self.g.height
        hw, hh = target_width / 2, target_height / 2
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

        us, vs = sensor_pixels(u, v, cam)
        inside = (z > 0.05) & (us > 0) & (us < cam.width) & (vs > 0) & (vs < cam.height)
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
        us, vs = sensor_pixels(uc, vc, cam)
        in_img = (us > 0) & (us < cam.width) & (vs > 0) & (vs < cam.height) & (zc > 0.05)
        if cam.observation_contract == 'lamp':
            # Match the calibrated onboard frontend's virtual training FoV,
            # even when physical RAW sensor dimensions are 4:3.
            fx = cam.fx if cam.fx is not None else cam.f
            fy = cam.fy if cam.fy is not None else cam.f
            cx = cam.cx if cam.cx is not None else cam.width/2
            cy = cam.cy if cam.cy is not None else cam.height/2
            uv = torch.stack([(uc-cx)/(fx*0.8540813798),
                              -(vc-cy)/(fy*0.4804207761)], -1)
        min_area = (cam.min_blob_px * sc) ** 2 * 4.0
        blob_ok = in_img & (area > min_area)
        det_mode = torch.zeros(N, dtype=torch.long, device=dev)
        if self.realistic_range_gates and cam.lamp_length is not None:
            # Match real onboard/vision.c 800x424 distance thresholds:
            # lamp pair: 0.33 m <= z <= 7.92 m; point pair: 3.18 m <= z <= 14.3 m;
            # blind outside [0.33 m, 14.3 m].
            lamp_ok_dist = (zc >= 0.33) & (zc <= 7.92)
            point_ok_dist = (zc > 7.92) & (zc <= 14.3)
            blob_ok = blob_ok & (lamp_ok_dist | point_ok_dist)
            det_mode = torch.where(blob_ok & lamp_ok_dist, torch.ones_like(det_mode), det_mode)
            det_mode = torch.where(blob_ok & point_ok_dist, torch.full_like(det_mode, 2), det_mode)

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

        # Preserve historical apparent-area range unless this profile names
        # the physical calibrated lamp geometry used by the runtime.
        if cam.lamp_length is not None:
            hw = cam.target_width/2
            hl = cam.lamp_length/2
            lamp_signs=torch.tensor([[1.,-1.],[1.,1.],[-1.,1.],[-1.,-1.]],
                                   device=dev,dtype=dt)
            lamp_pts=(p_G.unsqueeze(1)
                      +lamp_signs[None,:,0:1]*hw*R_G[:,:,1].unsqueeze(1)
                      +lamp_signs[None,:,1:2]*hl*R_G[:,:,2].unsqueeze(1))
            lu,lv,lz=project(p_b,q,lamp_pts,cam,self.R_bc)
            if noise:
                lu=lu+torch.randn_like(lu)*cam.corner_px_noise*sc
                lv=lv+torch.randn_like(lv)*cam.corner_px_noise*sc
            z_est = lamp_range_from_corners(lu, lv, cam)
        else:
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
            # Two-state Markov burst dropout (avg duration ~180 ms @ 30 Hz) + independent drops
            if self._burst_drop is None or self._burst_drop.shape[0] != N or self._burst_drop.device != dev:
                self._burst_drop = torch.zeros(N, dtype=torch.bool, device=dev)
            enter_burst = torch.rand(N, device=dev) < 0.012
            stay_burst = torch.rand(N, device=dev) < 0.80
            self._burst_drop = torch.where(self._burst_drop, stay_burst, enter_burst)
            drop = (torch.rand(N, device=dev) < cam.dropout_prob) | self._burst_drop
            blob_ok = blob_ok & ~drop
            quad_ok = quad_ok & ~drop
            det_mode = torch.where(blob_ok, det_mode, torch.zeros_like(det_mode))
            # Occasional false-positive distractor detection (~0.4% of frames)
            fp_prob = getattr(cam, "false_positive_prob", 0.004)
            if self.realistic_range_gates and fp_prob > 0.0:
                fp_mask = torch.rand(N, device=dev) < fp_prob
                if fp_mask.any():
                    rand_uv = (torch.rand((N, 2), device=dev, dtype=uv.dtype) * 1.8 - 0.9)
                    uv = torch.where(fp_mask.unsqueeze(-1), rand_uv, uv)
                    blob_ok = blob_ok | fp_mask
                    quad_ok = quad_ok & ~fp_mask
                    det_mode = torch.where(fp_mask, torch.full_like(det_mode, 2), det_mode)

        # ranges with heavy multiplicative noise far away: at 15 m a 140 mm gate
        # is ~10 processing px wide, so the size-based range is nearly useless
        if noise:
            rel = (z_est / 15.0).clamp(0.2, 1.0)
            sigma = torch.where(det_mode == 2, 0.25 + 0.15 * rel.detach(), 0.05 + 0.45 * rel.detach())
            z_est = z_est * (1.0 + sigma * torch.randn_like(z_est))
            if self.realistic_range_gates:
                # Point-pair board-width range systematically overestimates at oblique viewing angles
                cos_view = (R_G[:, :, 0] * ((p_b - p_G) / (p_b - p_G).norm(dim=-1, keepdim=True).clamp_min(1e-4))).sum(-1).abs().clamp(0.35, 1.0)
                z_est = torch.where(det_mode == 2, z_est / cos_view, z_est)
            z_est = z_est.clamp(0.15, 30.0)

        result = dict(uv=uv, area=area, aspect=aspect, n_b=n_b, quad_ok=quad_ok,
                      blob_ok=blob_ok, det_mode=det_mode, z_est=z_est, corners_px=pt, depth=zc)
        if cam.lamp_length is not None:
            # Expose the exact same noisy lamp endpoints already computed for
            # the range proxy (zero extra RNG draws, zero true-pose leakage).
            lus, lvs = sensor_pixels(lu, lv, cam)
            lamp_inside = ((lz > .05) & (lus > 0) & (lus < cam.width) &
                           (lvs > 0) & (lvs < cam.height)).all(-1)
            result['lamp_endpoints_valid'] = blob_ok & lamp_inside
            result['lamp_endpoints_px'] = torch.stack((lus, lvs), -1)
        return result
