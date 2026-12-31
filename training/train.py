"""PPO for the microchick robot (torch on GPU, physics on CPU threads).
Usage: python training/train.py --envs 1024 --threads 16 --iters 1500 --out runs/example
Writes runs/<name>/{log.csv, model_<it>.pt, policy.npz (numpy MLP for eval / deployment)}."""
import argparse
import csv
import math
import os
import shutil
import time

import numpy as np
import torch
import torch.nn as nn

from microchick.simulation.env import ChickEnv


class RunningNorm:
    def __init__(self, dim, device):
        self.mean = torch.zeros(dim, device=device)
        self.var = torch.ones(dim, device=device)
        self.count = 1e-4

    def update(self, x):
        bm, bv, bc = x.mean(0), x.var(0, unbiased=False), x.shape[0]
        d = bm - self.mean
        tot = self.count + bc
        self.mean += d * bc / tot
        self.var = (self.var * self.count + bv * bc + d ** 2 * self.count * bc / tot) / tot
        self.count = tot

    def __call__(self, x):
        return torch.clamp((x - self.mean) / torch.sqrt(self.var + 1e-8), -5.0, 5.0)


def mlp(i, o, hidden=(256, 128, 64)):
    layers, d = [], i
    for h in hidden:
        layers += [nn.Linear(d, h), nn.ELU()]
        d = h
    layers.append(nn.Linear(d, o))
    return nn.Sequential(*layers)


class ActorCritic(nn.Module):
    def __init__(self, od, ad, pd):
        super().__init__()
        self.actor = mlp(od, ad)
        self.critic = mlp(od + pd, 1)          # asymmetric: the critic also sees privileged state
        self.log_std = nn.Parameter(torch.full((ad,), -0.5))

    def dist(self, o):
        return torch.distributions.Normal(self.actor(o), self.log_std.exp())

    def value(self, o, p):
        return self.critic(torch.cat([o, p], -1)).squeeze(-1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--envs", type=int, default=1024)
    ap.add_argument("--threads", type=int, default=16)
    ap.add_argument("--iters", type=int, default=1500)
    ap.add_argument("--steps", type=int, default=24)
    ap.add_argument("--out", default="runs/v1")
    ap.add_argument("--seed", type=int, default=1)
    # smooth policy (after Mysore et al. 2021, "CAPS"), on the actor's mean output, so exploration noise is not charged:
    # --smooth-t: weight of |mean(o[t+1]) - mean(o[t])|^2; --smooth-s: weight of |mean(o + noise) - mean(o)|^2 with
    # noise of --smooth-eps standard deviations of each (normalized) input = a price on the gain to every input
    ap.add_argument("--smooth-t", type=float, default=0.0)
    ap.add_argument("--smooth-s", type=float, default=0.0)
    ap.add_argument("--smooth-eps", type=float, default=0.05)
    # teacher (src/microchick/policy/teacher.py: the LQR as a function of the policy's inputs; CHICK_PROFILE=v9).
    # The first --bc-iters
    # iterations the teacher acts (+ --bc-noise) and the actor only copies it (the critic learns the teacher's value);
    # after that PPO, with --teacher-w * |mean(o) - teacher(o)|^2 in the loss: the policy leaves the teacher only
    # where the reward pays for it. policy_bc.npz = the plain copy.
    ap.add_argument("--teacher", default=None, metavar="GAINS.json")
    ap.add_argument("--teacher-w", type=float, default=0.0)
    ap.add_argument("--bc-iters", type=int, default=0)
    ap.add_argument("--bc-noise", type=float, default=0.05)
    # --teacher-vmax V: where the speed command is beyond V m/s the policy is not held to the teacher (the LQR was made
    # for |vx| <= 0.8: at 2 m/s it needs 5-9 m to stop and falls when reversing - simulator)
    ap.add_argument("--teacher-vmax", type=float, default=None)
    # --teacher-verr E: ... nor where the speed is more than E m/s off the command (a hard stop: the command is at
    # 0 long before the robot)
    ap.add_argument("--teacher-verr", type=float, default=None)
    ap.add_argument("--std0", type=float, default=None, help="action noise sd PPO starts with (default exp(-0.5))")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    import json
    from microchick.simulation import env as CE

    json.dump(
        {k: getattr(CE, k) for k in dir(CE) if k.isupper() and isinstance(getattr(CE, k), (int, float, str, tuple))},
        open(os.path.join(a.out, "env.json"), "w"),
        indent=1,
    )
    json.dump(vars(a), open(os.path.join(a.out, "args.json"), "w"), indent=1)
    dev = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    torch.manual_seed(a.seed)
    env = ChickEnv(n_envs=a.envs, n_threads=a.threads, seed=a.seed)
    od, ad, pd, N, T = env.obs_dim, env.act_dim, env.priv_dim, a.envs, a.steps
    ac = ActorCritic(od, ad, pd).to(dev)
    opt = torch.optim.Adam(ac.parameters(), lr=1e-3)
    norm = RunningNorm(od, dev)
    pnorm = RunningNorm(pd, dev)
    # per second as at 100 Hz
    gamma, lam, clip, lr, kl_t = 0.99 ** (CE.DT / 0.01), 0.95 ** (CE.DT / 0.01), 0.2, 1e-3, 0.01
    teacher = None
    if a.teacher:
        from microchick.policy.teacher import LqrTeacher
        assert CE.AUTO_TRIM, "the teacher needs the adapting trim: CHICK_PROFILE=v9"
        teacher = LqrTeacher(a.teacher)
        assert abs(teacher.hz * CE.DT - 1.0) < 1e-9, "teacher gains for %d Hz, env step %g s" % (teacher.hz, CE.DT)
        shutil.copy(a.teacher, os.path.join(a.out, "teacher.json"))
    if a.std0:
        with torch.no_grad():
            ac.log_std.fill_(math.log(a.std0))

    def save_policy(name):
        W = {}
        for k, p in ac.actor.state_dict().items():
            W["actor." + k] = p.cpu().numpy()
        np.savez(
            os.path.join(a.out, name),
            obs_mean=norm.mean.cpu().numpy(),
            obs_var=norm.var.cpu().numpy(),
            profile=np.array(CE.PROFILE),
            hz=np.array(int(round(1.0 / CE.DT))),
            **W,
        )

    def F(x):
        return torch.as_tensor(np.asarray(x, dtype=np.float32), device=dev)
    obs = F(env.obs())
    priv = F(env.priv())
    log = open(os.path.join(a.out, "log.csv"), "w", newline="")
    lw = csv.writer(log)
    lw.writerow(
        [
            "iter",
            "steps",
            "sec",
            "rew_step",
            "ep_len",
            "fall_rate",
            "v_err",
            "w_err",
            "h_err",
            "kl",
            "lr",
            "std",
            "x_err",
            "yaw_err",
            "mean_step",
            "mean_sens",
            "teacher_err",
        ]
    )
    ep_len = np.zeros(N)
    done_lens, t0, total = [], time.time(), 0
    for it in range(a.iters + 1):
        obs_buf = torch.zeros(T, N, od, device=dev)
        A = torch.zeros(T, N, ad, device=dev)
        O2 = torch.zeros(T, N, od, device=dev)
        LP = torch.zeros(T, N, device=dev)
        V = torch.zeros(T, N, device=dev)
        Pv = torch.zeros(T, N, pd, device=dev)
        Rw = torch.zeros(T, N, device=dev)
        Dn = torch.zeros(T, N, device=dev)
        TA = torch.zeros(T, N, ad, device=dev)                 # what the teacher does at each observation
        TM = torch.ones(T, N, device=dev)                      # 1 where the policy is held to it
        bc = teacher is not None and it < a.bc_iters
        if teacher is not None and it == a.bc_iters and it > 0:
            lr = 3e-4
        falls = 0
        ev, ew, eh, ex, ey = [], [], [], [], []
        with torch.no_grad():
            for t in range(T):
                norm.update(obs)
                pnorm.update(priv)
                on, pn = norm(obs), pnorm(priv)
                d = ac.dist(on)
                if teacher is not None:
                    TA[t] = torch.clamp(F(teacher(obs.cpu().numpy())), -1.0, 1.0)
                    if a.teacher_vmax is not None:
                        TM[t] = (obs[:, 12].abs() * CE.VX_MAX <= a.teacher_vmax).float()
                    if a.teacher_verr is not None:
                        TM[t] = TM[t] * ((F(env.v_fwd) - obs[:, 12] * CE.VX_MAX).abs() <= a.teacher_verr).float()
                act = TA[t] + a.bc_noise * torch.randn_like(TA[t]) if bc else d.sample()
                obs_buf[t], A[t], LP[t] = on, act, d.log_prob(act).sum(-1)
                V[t], Pv[t] = ac.value(on, pn), pn
                o2, r, done, info, term = env.step(act.cpu().numpy())
                r = F(r)
                if info["timeout"].any():                      # bootstrap through time limits
                    idx = np.where(info["timeout"])[0]
                    vt = ac.value(norm(F(term[0][idx])), pnorm(F(term[1][idx])))
                    r[idx] += gamma * vt
                Rw[t], Dn[t] = r, torch.tensor(done, device=dev, dtype=torch.float32)
                ep_len += 1
                for i in np.where(done)[0]:
                    done_lens.append(ep_len[i])
                    ep_len[i] = 0
                falls += int(info["fell"].sum())
                ev.append(info["v_err"].mean())
                ew.append(info["w_err"].mean())
                eh.append(info["h_err"].mean())
                ex.append(info["x_err"].mean())
                ey.append(info["yaw_err"].mean())
                obs, priv = F(o2), F(env.priv())
                O2[t] = norm(obs)                              # next observation (a reset one where done: masked out)
            v_last = ac.value(norm(obs), pnorm(priv))
            adv = torch.zeros_like(Rw)
            g = torch.zeros(N, device=dev)
            for t in reversed(range(T)):
                vn = v_last if t == T - 1 else V[t + 1]
                delta = Rw[t] + gamma * vn * (1 - Dn[t]) - V[t]
                g = delta + gamma * lam * (1 - Dn[t]) * g
                adv[t] = g
            ret = adv + V
        total += N * T
        # ---- PPO update
        Of, Af, LPf, Advf, Retf, Vf, Pf, O2f, Dnf, TAf, TMf = (
            x.reshape(T * N, *x.shape[2:]) for x in (obs_buf, A, LP, adv, ret, V, Pv, O2, Dn, TA, TM)
        )
        sts, sss, tes = [], [], []
        Advf = (Advf - Advf.mean()) / (Advf.std() + 1e-8)
        kls = []
        for ep in range(5):
            perm = torch.randperm(T * N, device=dev)
            for mb in perm.chunk(4):
                d = ac.dist(Of[mb])
                lp = d.log_prob(Af[mb]).sum(-1)
                ratio = torch.exp(lp - LPf[mb])
                pl = -torch.min(ratio * Advf[mb], torch.clamp(ratio, 1 - clip, 1 + clip) * Advf[mb]).mean()
                v = ac.value(Of[mb], Pf[mb])
                vc = Vf[mb] + torch.clamp(v - Vf[mb], -clip, clip)
                vl = torch.max((v - Retf[mb]) ** 2, (vc - Retf[mb]) ** 2).mean()
                ent = d.entropy().sum(-1).mean()
                mu = d.mean
                st = (((ac.actor(O2f[mb]) - mu) ** 2).sum(-1) * (1 - Dnf[mb])).mean()
                ss = ((ac.actor(Of[mb] + a.smooth_eps * torch.randn_like(Of[mb])) - mu) ** 2).sum(-1).mean()
                sts.append(st.item())
                sss.append(ss.item())
                te = (
                    (((mu - TAf[mb]) ** 2).sum(-1) * (1.0 if bc else TMf[mb])).mean()
                    if teacher is not None
                    else torch.zeros((), device=dev)
                )
                tes.append(te.item())
                if bc:
                    loss = 100.0 * te + 1.0 * vl
                else:
                    loss = pl + 1.0 * vl - 0.003 * ent + a.smooth_t * st + a.smooth_s * ss + a.teacher_w * te
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(ac.parameters(), 1.0)
                opt.step()
                with torch.no_grad():
                    kl = (LPf[mb] - lp).mean().item()
                kls.append(kl)
                if bc:
                    lr = 1e-3 if it < 0.6 * a.bc_iters else 2e-4
                elif kl > 2 * kl_t:
                    lr = max(1e-5, lr / 1.5)
                elif kl < kl_t / 2:
                    lr = min(1e-2, lr * 1.5)
                for pg in opt.param_groups:
                    pg["lr"] = lr
        mlen = float(np.mean(done_lens[-200:])) if done_lens else float(ep_len.mean())
        row = [it, total, round(time.time() - t0), round(Rw.mean().item(), 4), round(mlen, 1),
               round(falls / (N * T * CE.DT) * 100, 3), round(float(np.mean(ev)), 3), round(float(np.mean(ew)), 3),
               round(float(np.mean(eh)) * 1000, 1), round(float(np.mean(kls)), 4), round(lr, 6),
               round(ac.log_std.exp().mean().item(), 3), round(float(np.mean(ex)), 4), round(float(np.mean(ey)), 4),
               round(float(np.sqrt(np.mean(sts) / ad)), 4), round(float(np.sqrt(np.mean(sss) / ad)), 4),
               round(float(np.sqrt(np.mean(tes) / ad)), 5)]
        lw.writerow(row)
        log.flush()
        if it % 10 == 0:
            print(
                "it %4d  steps %9d  %5ds  rew %.4f  len %6.1f  falls/100s %.2f  v_err %.3f  w_err %.3f  h_err %.1fmm "
                " std %.3f  x_err %.3f m  yaw_err %.3f  mean step %.4f  sens %.4f  teacher %.4f%s"
                % (
                    it,
                    total,
                    row[2],
                    row[3],
                    row[4],
                    row[5],
                    row[6],
                    row[7],
                    row[8],
                    row[11],
                    row[12],
                    row[13],
                    row[14],
                    row[15],
                    row[16],
                    "  (copying)" if bc else "",
                ),
                flush=True,
            )
        if it % 100 == 0 or it == a.iters:
            torch.save(
                dict(ac=ac.state_dict(), mean=norm.mean, var=norm.var, pmean=pnorm.mean, pvar=pnorm.var, it=it),
                os.path.join(a.out, "model_%d.pt" % it),
            )
            save_policy("policy.npz")
        if teacher is not None and it == a.bc_iters - 1:
            save_policy("policy_bc.npz")
    env.close()


if __name__ == "__main__":
    main()
