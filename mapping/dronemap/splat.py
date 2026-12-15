"""A 3D Gaussian splat of the scene, trained with gsplat 1.5 (CUDA, compiled for the GB10) from the undistorted
images and their poses, in the map's metres (east, north, up).

  - MCMC densification (gsplat.strategy.MCMCStrategy): a fixed budget of Gaussians (--max-gaussians), so the memory
    and the time are known in advance, and few floaters in the empty air between the drone and the ground.
  - A colour correction per image (3x3 + offset, learned): the drone's camera changes its exposure and white
    balance as it flies, and without this the splat bakes those changes in as blotches. The ortho stage renders
    with none, i.e. the average look.
  - Anti-aliased rasterisation: the orthophoto is rendered at another scale than the photos were taken at.

Writes splat.ply (the standard 3DGS layout: SuperSplat and other viewers open it) and splat.pt (for the ortho stage).
"""
import os
import time

import cv2
import numpy as np
import torch
import torch.nn.functional as F

from .colmap_io import Model, qvec_to_rot

C0 = 0.28209479177387814  # the 0th spherical harmonic


def load_scene(model_dir, image_dir, device):
    m = Model.read(model_dir)
    ids = sorted(m.images)
    imgs, views, Ks = [], [], []
    for i in ids:
        im = m.images[i]
        cam = m.cameras[im["camera_id"]]
        if cam["model"] != "PINHOLE":
            raise ValueError(f"camera {cam['model']}: the splat needs undistorted (PINHOLE) cameras")
        fx, fy, cx, cy = cam["params"]
        V = np.eye(4)
        V[:3, :3] = qvec_to_rot(im["q"])
        V[:3, 3] = im["t"]
        bgr = cv2.imread(os.path.join(image_dir, im["name"]))
        imgs.append(torch.from_numpy(np.ascontiguousarray(bgr[:, :, ::-1])))
        views.append(V)
        Ks.append([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
    shapes = {tuple(x.shape) for x in imgs}
    if len(shapes) != 1:
        raise ValueError(f"images of different sizes: {shapes}")
    return {"model": m, "names": [m.images[i]["name"] for i in ids],
            "images": torch.stack(imgs).to(device),                                   # N x H x W x 3 uint8
            "viewmats": torch.tensor(np.array(views), dtype=torch.float32, device=device),
            "Ks": torch.tensor(np.array(Ks), dtype=torch.float32, device=device)}


def init_gaussians(m, device, init_opacity=0.5, init_scale=0.1):
    xyz, rgb, err = m.points["xyz"], m.points["rgb"] / 255.0, m.points["error"]
    keep = err < np.percentile(err, 98) if len(err) > 100 else np.ones(len(err), bool)
    med = np.median(xyz[keep], axis=0)
    dist = np.linalg.norm(xyz - med, axis=1)
    keep &= dist < 2.5 * np.percentile(dist[keep], 99)
    xyz, rgb = xyz[keep], rgb[keep]
    from scipy.spatial import cKDTree
    d, _ = cKDTree(xyz).query(xyz, k=4)
    nn = np.sqrt((d[:, 1:] ** 2).mean(1)).clip(1e-3, None)
    n = len(xyz)
    quats = torch.randn(n, 4)
    quats /= quats.norm(dim=1, keepdim=True)
    t = lambda a: torch.tensor(a, dtype=torch.float32)  # noqa: E731
    params = torch.nn.ParameterDict({
        "means": torch.nn.Parameter(t(xyz)),
        "scales": torch.nn.Parameter(t(np.log(nn * init_scale))[:, None].repeat(1, 3)),
        "quats": torch.nn.Parameter(quats),
        "opacities": torch.nn.Parameter(torch.logit(torch.full((n,), init_opacity))),
        "sh0": torch.nn.Parameter(t((rgb - 0.5) / C0)[:, None, :]),
        "shN": torch.nn.Parameter(torch.zeros(n, 15, 3)),
    }).to(device)
    return params


def _blur(x, k):
    c = x.shape[1]
    x = F.conv2d(x, k.view(1, 1, -1, 1).expand(c, 1, -1, 1), groups=c)
    return F.conv2d(x, k.view(1, 1, 1, -1).expand(c, 1, 1, -1), groups=c)


def ssim(a, b, k):
    """Structural similarity of two H x W x 3 images in 0-1 (11-px Gaussian window, valid region)."""
    x, y = a.permute(2, 0, 1)[None], b.permute(2, 0, 1)[None]
    mx, my = _blur(x, k), _blur(y, k)
    sx, sy, sxy = _blur(x * x, k) - mx * mx, _blur(y * y, k) - my * my, _blur(x * y, k) - mx * my
    c1, c2 = 0.01 ** 2, 0.03 ** 2
    return (((2 * mx * my + c1) * (2 * sxy + c2)) / ((mx * mx + my * my + c1) * (sx + sy + c2))).mean()


def render(params, viewmats, Ks, w, h, sh_degree=3, camera_model="pinhole", mode="RGB", colors=None,
           mask=None):
    from gsplat import rasterization
    p = params
    sel = (lambda v: v[mask]) if mask is not None else (lambda v: v)
    if colors is None:
        colors = torch.cat([sel(p["sh0"]), sel(p["shN"])], 1)
    else:
        sh_degree = None
    return rasterization(sel(p["means"]), sel(p["quats"]), torch.exp(sel(p["scales"])),
                         torch.sigmoid(sel(p["opacities"])), colors, viewmats, Ks, w, h, sh_degree=sh_degree,
                         packed=False, render_mode=mode, rasterize_mode="antialiased", camera_model=camera_model)


def train(model_dir, image_dir, out_dir, iters=15000, max_gaussians=1_500_000, sh_degree=3, seed=0, log=print):
    from gsplat.strategy import MCMCStrategy
    torch.manual_seed(seed)
    dev = torch.device("cuda")
    os.makedirs(out_dir, exist_ok=True)
    sc = load_scene(model_dir, image_dir, dev)
    m = sc["model"]
    n_img, H, W, _ = sc["images"].shape
    _, cams = m.centers()
    scene_scale = 1.1 * float(np.max(np.linalg.norm(cams - cams.mean(0), axis=1)))
    params = init_gaussians(m, dev)
    log(f"  {n_img} images {W}x{H}, {len(params['means'])} points to start from, scene radius {scene_scale:.0f} m, "
        f"{iters} steps, at most {max_gaussians:,} Gaussians")

    lrs = {"means": 1.6e-4 * scene_scale, "scales": 5e-3, "quats": 1e-3, "opacities": 5e-2, "sh0": 2.5e-3,
           "shN": 2.5e-3 / 20}
    opts = {k: torch.optim.Adam([{"params": params[k], "lr": lr, "name": k}], eps=1e-15) for k, lr in lrs.items()}
    sched = torch.optim.lr_scheduler.ExponentialLR(opts["means"], gamma=0.01 ** (1.0 / iters))
    # The colour correction: per image, colour' = (I + A) colour + b, starting at none.
    app = torch.zeros(n_img, 3, 4, device=dev, requires_grad=True)
    app_opt = torch.optim.Adam([app], lr=1e-3)
    eye = torch.eye(3, device=dev)

    strategy = MCMCStrategy(cap_max=max_gaussians, refine_stop_iter=int(iters * 0.83), verbose=False)
    strategy.check_sanity(params, opts)
    state = strategy.initialize_state()
    k = torch.exp(-((torch.arange(11, device=dev) - 5.0) ** 2) / (2 * 1.5 ** 2))
    k = k / k.sum()
    order = torch.randperm(n_img)
    t0, last, last_step = time.monotonic(), time.monotonic(), 0
    psnrs = []
    for step in range(iters):
        i = int(order[step % n_img])
        if step % n_img == n_img - 1:
            order = torch.randperm(n_img)
        deg = min(step // 1000, sh_degree)
        out, _, info = render(params, sc["viewmats"][i:i + 1], sc["Ks"][i:i + 1], W, H, sh_degree=deg)
        pred = out[0].clamp(0, 1)
        A = app[i]
        pred = (pred.reshape(-1, 3) @ (eye + A[:, :3]).T + A[:, 3]).reshape(H, W, 3)
        gt = sc["images"][i].float() / 255.0
        l1 = (pred - gt).abs().mean()
        loss = 0.8 * l1 + 0.2 * (1 - ssim(pred, gt, k))
        loss = loss + 0.01 * torch.sigmoid(params["opacities"]).mean() + 0.01 * torch.exp(params["scales"]).mean()
        # The corrections average to none: otherwise the splat's colours and every image's correction can drift
        # together (the same pictures, washed-out colours in the orthophoto, which is rendered without one).
        loss = loss + 1e-3 * (A ** 2).sum() + (app.mean(0) ** 2).sum()
        loss.backward()
        for o in opts.values():
            o.step()
            o.zero_grad(set_to_none=True)
        app_opt.step()
        app_opt.zero_grad(set_to_none=True)
        sched.step()
        strategy.step_post_backward(params=params, optimizers=opts, state=state, step=step, info=info,
                                    lr=sched.get_last_lr()[0])
        if step >= iters - n_img:
            with torch.no_grad():
                psnrs.append(float(-10 * torch.log10(((pred - gt) ** 2).mean())))
        if step % 1000 == 0 or step == iters - 1 or time.monotonic() - last > 60:
            now = time.monotonic()
            rate = (step - last_step) / max(now - last, 1e-6) if step > last_step else (step + 1) / (now - t0)
            last, last_step = now, step
            with torch.no_grad():
                psnr = float(-10 * torch.log10(((pred - gt) ** 2).mean()))
            # the rate of the last stretch: it falls as the Gaussians fill their budget
            log(f"  step {step:6d}  loss {loss.item():.4f}  PSNR {psnr:5.2f} dB  "
                f"{len(params['means']):,} Gaussians  {rate:5.1f} steps/s  "
                f"{(iters - step - 1) / max(rate, 1e-6) / 60:4.1f} min to go")
    secs = time.monotonic() - t0
    # MCMC keeps its dead Gaussians (opacity under 0.005) and its noise drifts them, kilometres away by the end:
    # invisible, but half of the budget on the test flight. They do not go into the files.
    with torch.no_grad():
        alive = (torch.sigmoid(params["opacities"]) >= 0.005) & torch.isfinite(params["means"]).all(1)
        params = torch.nn.ParameterDict({k: torch.nn.Parameter(v[alive]) for k, v in params.items()})
    ckpt = os.path.join(out_dir, "splat.pt")
    torch.save({"params": {k: v.detach().cpu() for k, v in params.items()}, "sh_degree": sh_degree}, ckpt)
    ply = os.path.join(out_dir, "splat.ply")
    write_ply(ply, params)
    psnr = float(np.mean(psnrs)) if psnrs else None
    log(f"  trained in {secs / 60:.1f} min: {len(params['means']):,} Gaussians, PSNR over the last pass "
        f"{psnr:.2f} dB -> {ply}")
    return {"checkpoint": ckpt, "ply": ply, "gaussians": int(len(params["means"])), "psnr": psnr,
            "train_seconds": round(secs, 1), "iters": iters, "images": int(n_img)}


def write_ply(path, params):
    """The standard 3DGS .ply (x y z, normals, f_dc, f_rest channel by channel, opacity, scale, rot w x y z)."""
    p = {k: v.detach().float().cpu().numpy() for k, v in params.items()}
    n = len(p["means"])
    rest = p["shN"].transpose(0, 2, 1).reshape(n, -1)  # N x 3 x 15 -> channel-major, as the original layout
    quats = p["quats"] / np.linalg.norm(p["quats"], axis=1, keepdims=True)
    cols = ([("x", p["means"][:, 0]), ("y", p["means"][:, 1]), ("z", p["means"][:, 2])] +
            [(f"n{a}", np.zeros(n)) for a in "xyz"] +
            [(f"f_dc_{j}", p["sh0"][:, 0, j]) for j in range(3)] +
            [(f"f_rest_{j}", rest[:, j]) for j in range(rest.shape[1])] +
            [("opacity", p["opacities"])] +
            [(f"scale_{j}", p["scales"][:, j]) for j in range(3)] +
            [(f"rot_{j}", quats[:, j]) for j in range(4)])
    arr = np.empty(n, dtype=[(name, "<f4") for name, _ in cols])
    for name, v in cols:
        arr[name] = v
    header = "ply\nformat binary_little_endian 1.0\nelement vertex %d\n" % n
    header += "".join(f"property float {name}\n" for name, _ in cols) + "end_header\n"
    with open(path, "wb") as fh:
        fh.write(header.encode())
        fh.write(arr.tobytes())


def load(ckpt, device="cuda"):
    d = torch.load(ckpt, map_location=device)
    params = torch.nn.ParameterDict({k: torch.nn.Parameter(v.to(device)) for k, v in d["params"].items()})
    return params, d.get("sh_degree", 3)

