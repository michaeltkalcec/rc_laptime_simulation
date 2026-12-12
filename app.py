"""
RC LapSim - Baseline vs. Option

    streamlit run app.py
"""
import copy
import json
import pathlib

import numpy as np
import plotly.graph_objects as go
import streamlit as st
import yaml
from plotly.subplots import make_subplots

from rcsim import sim
from rcsim.params import GROUPS, get, put
from rcsim.lapsim import MODES

st.set_page_config(page_title="RC LapSim", layout="wide")
C_B, C_O = "#2a78d6", "#eb6834"
CFG = sim.CONFIG_DIR


def yaml_files(hardpoints=False):
    files = sorted(p.name for p in CFG.glob("*.yaml"))
    return [f for f in files if ("hardpoints" in f) == hardpoints]


@st.cache_resource(max_entries=30, show_spinner=False)
def run_cached(key):
    return sim.run(json.loads(key))


# ------------------------------------------------------------------ state
if "base" not in st.session_state:
    st.session_state.base = sim.load_setup("baseline.yaml")
    st.session_state.opt = copy.deepcopy(st.session_state.base)
    st.session_state.gen = 0  # bump to reset widget keys


def reset_widgets():
    st.session_state.gen += 1


with st.sidebar:
    st.header("Setups")
    bfile = st.selectbox("Baseline laden", yaml_files(), index=yaml_files().index("baseline.yaml")
                         if "baseline.yaml" in yaml_files() else 0)
    c1, c2 = st.columns(2)
    if c1.button("Baseline laden", width="stretch"):
        st.session_state.base = sim.load_setup(bfile)
        reset_widgets()
    if c2.button("Option = Baseline", width="stretch"):
        st.session_state.opt = copy.deepcopy(st.session_state.base)
        reset_widgets()
    ofile = st.selectbox("Option laden", yaml_files(), key="ofile")
    if st.button("Option laden", width="stretch"):
        st.session_state.opt = sim.load_setup(ofile)
        reset_widgets()
    st.divider()
    for label, key in (("Hardpoints Baseline", "base"), ("Hardpoints Option", "opt")):
        hps = yaml_files(True)
        cur = st.session_state[key]["suspension"]["hardpoints_file"]
        sel = st.selectbox(label, hps, index=hps.index(cur) if cur in hps else 0, key=f"hp_{key}")
        st.session_state[key]["suspension"]["hardpoints_file"] = sel
    st.divider()
    name = st.text_input("Option speichern als", value="option.yaml")
    if st.button("Speichern", width="stretch"):
        if not name.endswith(".yaml"):
            name += ".yaml"
        out = copy.deepcopy(st.session_state.opt)
        out["name"] = name[:-5]
        (CFG / name).write_text(yaml.safe_dump(out, sort_keys=False, allow_unicode=True))
        st.success(f"Gespeichert: config/{name}")

base, opt = st.session_state.base, st.session_state.opt
tabs = st.tabs(["Ergebnis", "Fahrdynamik", "Kinematik", "Reifen", "Setup"])

# ------------------------------------------------------------------ setup tab (first, so values apply)
with tabs[4]:
    st.caption("Links Baseline, rechts Option. Geänderte Option-Werte sind markiert. Hardpoints werden in "
               "config/*hardpoints*.yaml gepflegt.")
    g = st.session_state.gen
    for group, rows in GROUPS.items():
        n_diff = sum(get(base, p) != get(opt, p) for p, *_ in rows)
        with st.expander(f"{group}" + (f"  ·  {n_diff} Änderung(en)" if n_diff else ""), expanded=(group == "Vorderachse")):
            h = st.columns([3, 2, 2, 1])
            h[0].markdown("**Parameter**"); h[1].markdown("**Baseline**"); h[2].markdown("**Option**")
            for path, label, unit, step, lo, hi, fmt in rows:
                c = st.columns([3, 2, 2, 1])
                c[0].markdown(f"{label} <span style='opacity:.6'>[{unit}]</span>", unsafe_allow_html=True)
                bv = c[1].number_input(label, lo, hi, float(get(base, path)), step, fmt, key=f"b{g}_{path}",
                                       label_visibility="collapsed")
                ov = c[2].number_input(label, lo, hi, float(get(opt, path)), step, fmt, key=f"o{g}_{path}",
                                       label_visibility="collapsed")
                put(base, path, bv)
                put(opt, path, ov)
                if abs(ov - bv) > 1e-12:
                    c[3].markdown(f"<span style='color:{C_O}'>Δ {ov - bv:+g}</span>", unsafe_allow_html=True)

# ------------------------------------------------------------------ compute
with st.spinner("Rechne ..."):
    try:
        RB = run_cached(sim.setup_key(base))
        RO = run_cached(sim.setup_key(opt))
    except Exception as e:  # noqa: BLE001
        st.error(f"Berechnung fehlgeschlagen: {e}")
        st.stop()
LB, LO, GB, GO = RB["lap"], RO["lap"], RB["gg"], RO["gg"]


def fig_layout(fig, h=380, **kw):
    kw.setdefault("hovermode", "x unified")
    fig.update_layout(height=h, margin=dict(l=10, r=10, t=30, b=10), legend=dict(orientation="h", y=1.08), **kw)
    return fig


def metric(col, label, b, o, fmt="{:.3f}", unit="", better="low"):
    d = o - b
    col.metric(label, fmt.format(o) + unit, (fmt.format(d) if abs(d) > 1e-9 else "±0") + unit,
               delta_color={"low": "inverse", "high": "normal"}.get(better, "off"),
               help=f"Baseline: {fmt.format(b)}{unit}")


# ------------------------------------------------------------------ result tab
with tabs[0]:
    st.subheader(f"Option vs. Baseline  ·  Δ Rundenzeit {LO['lap_time'] - LB['lap_time']:+.3f} s")
    m = st.columns(6)
    metric(m[0], "Rundenzeit", LB["lap_time"], LO["lap_time"], unit=" s")
    metric(m[1], "Max. Querbeschl.", GB["ay_max"] / 9.81, GO["ay_max"] / 9.81, "{:.3f}", " g", "high")
    m[2].metric("Limitierende Achse", GO["limiting"], help=f"Baseline: {GB['limiting']}")
    metric(m[3], "LLTD vorne", GB["lltd_front"] * 100, GO["lltd_front"] * 100, "{:.1f}", " %", "none")
    metric(m[4], "v min", LB["v_min"], LO["v_min"], "{:.2f}", " m/s", "high")
    metric(m[5], "Verbrauch", LB["charge_mAh"], LO["charge_mAh"], "{:.1f}", " mAh/Rd")

    fig = make_subplots(rows=2, cols=1, shared_xaxes=True, row_heights=[0.68, 0.32], vertical_spacing=0.05)
    fig.add_trace(go.Scatter(x=LB["s"], y=LB["v"] * 3.6, name="Baseline", line=dict(color=C_B, width=2)), 1, 1)
    fig.add_trace(go.Scatter(x=LO["s"], y=LO["v"] * 3.6, name="Option", line=dict(color=C_O, width=2)), 1, 1)
    dt = LO["t"] - LB["t"]
    fig.add_trace(go.Scatter(x=LB["s"], y=dt, name="Δt (Option − Baseline)", line=dict(color="#888", width=2),
                             fill="tozeroy"), 2, 1)
    fig.update_yaxes(title_text="v [km/h]", row=1, col=1)
    fig.update_yaxes(title_text="Δt [s]", row=2, col=1)
    fig.update_xaxes(title_text="Strecke [m]", row=2, col=1)
    st.plotly_chart(fig_layout(fig, 520), width="stretch")

    c1, c2 = st.columns(2)
    with c1:
        mode = st.radio("Streckenkarte einfärben nach", ["Δv Option − Baseline", "v Baseline", "v Option",
                                                         "Limitierung Option"], horizontal=True)
        if mode.startswith("Δv"):
            col, cs, title = (LO["v"] - LB["v"]) * 3.6, "RdBu", "Δv [km/h]"
            lim = max(abs(col).max(), 0.1)
            marker = dict(color=col, colorscale=cs, cmin=-lim, cmax=lim, size=6, colorbar=dict(title=title))
        elif mode.startswith("Limitierung"):
            col = LO["mode"]
            marker = dict(color=col, colorscale=[[0, "#1baf7a"], [0.33, "#eda100"], [0.66, C_B], [1, C_O]],
                          cmin=0, cmax=3, size=6,
                          colorbar=dict(title="", tickvals=[0, 1, 2, 3], ticktext=MODES))
        else:
            L_ = LB if "Baseline" in mode else LO
            marker = dict(color=L_["v"] * 3.6, colorscale="Viridis", size=6, colorbar=dict(title="v [km/h]"))
        fm = go.Figure(go.Scatter(x=LB["x"], y=LB["y"], mode="markers", marker=marker,
                                  text=[f"s = {s:.1f} m" for s in LB["s"]], hoverinfo="text"))
        fm.update_yaxes(scaleanchor="x", scaleratio=1, visible=False)
        fm.update_xaxes(visible=False)
        st.plotly_chart(fig_layout(fm, 460, hovermode="closest"), width="stretch")
    with c2:
        fg = go.Figure()
        for G_, L_, c, n in ((GB, LB, C_B, "Baseline"), (GO, LO, C_O, "Option")):
            env_y = np.concatenate([G_["ay"], G_["ay"][::-1], -G_["ay"], -G_["ay"][::-1]]) / 9.81
            env_x = np.concatenate([G_["ax_acc"], -G_["ax_brk"][::-1], -G_["ax_brk"], G_["ax_acc"][::-1]]) / 9.81
            fg.add_trace(go.Scatter(x=env_y, y=env_x, name=f"Hüllkurve {n}", line=dict(color=c, width=2)))
            fg.add_trace(go.Scatter(x=L_["ay"] / 9.81, y=L_["ax"] / 9.81, mode="markers", name=f"Runde {n}",
                                    marker=dict(color=c, size=3, opacity=0.5)))
        fg.update_xaxes(title_text="ay [g]")
        fg.update_yaxes(title_text="ax [g]", scaleanchor="x", scaleratio=1)
        st.plotly_chart(fig_layout(fg, 500, hovermode="closest", title="g-g-Diagramm"), width="stretch")

# ------------------------------------------------------------------ vehicle dynamics tab
with tabs[1]:
    c = st.columns(5)
    metric(c[0], "Wankgradient vorne", GB["roll_grad_f"], GO["roll_grad_f"], "{:.2f}", " °/g")
    metric(c[1], "Wankgradient hinten", GB["roll_grad_r"], GO["roll_grad_r"], "{:.2f}", " °/g")
    metric(c[2], "Grip-Reserve vorne @ Limit", GB["reserve_front"] * 100, GO["reserve_front"] * 100, "{:.1f}", " %", "none")
    metric(c[3], "Grip-Reserve hinten @ Limit", GB["reserve_rear"] * 100, GO["reserve_rear"] * 100, "{:.1f}", " %", "none")
    metric(c[4], "Schräglauf-Differenz @ 1 g",
           float(np.interp(9.81, GB["ay"], GB["alpha_f"] - GB["alpha_r"])),
           float(np.interp(9.81, GO["ay"], GO["alpha_f"] - GO["alpha_r"])), "{:+.2f}", " °", "none")
    st.caption("Grip-Reserve: wie viel Seitenkraft die nicht limitierende Achse an der Grenze noch übrig hat. "
               "Schräglauf-Differenz αv − αh > 0: untersteuernd.")
    c1, c2 = st.columns(2)
    f1 = go.Figure()
    for G_, col, n in ((GB, C_B, "Baseline"), (GO, C_O, "Option")):
        f1.add_trace(go.Scatter(x=G_["ay"] / 9.81, y=G_["alpha_f"] - G_["alpha_r"], name=n, line=dict(color=col, width=2)))
    f1.update_xaxes(title_text="ay [g]"); f1.update_yaxes(title_text="αv − αh [°]")
    c1.plotly_chart(fig_layout(f1, 360, title="Eigenlenkverhalten (Handling-Diagramm)"), width="stretch")
    f2 = go.Figure()
    for G_, col, n in ((GB, C_B, "Baseline"), (GO, C_O, "Option")):
        f2.add_trace(go.Scatter(x=G_["ay"] / 9.81, y=G_["phi_f"], name=f"{n} vorne", line=dict(color=col, width=2)))
        f2.add_trace(go.Scatter(x=G_["ay"] / 9.81, y=G_["phi_r"], name=f"{n} hinten", line=dict(color=col, width=2, dash="dot")))
    f2.update_xaxes(title_text="ay [g]"); f2.update_yaxes(title_text="Wankwinkel [°]")
    c2.plotly_chart(fig_layout(f2, 360, title="Wankwinkel"), width="stretch")
    c3, c4 = st.columns(2)
    f3 = go.Figure()
    for G_, col, n in ((GB, C_B, "Baseline"), (GO, C_O, "Option")):
        for w, dash in (("front_o", "solid"), ("front_i", "dash"), ("rear_o", "dot"), ("rear_i", "dashdot")):
            f3.add_trace(go.Scatter(x=G_["ay"] / 9.81, y=G_["Fz_" + w], name=f"{n} {w}", line=dict(color=col, dash=dash)))
    f3.update_xaxes(title_text="ay [g]"); f3.update_yaxes(title_text="Radlast [N]")
    c3.plotly_chart(fig_layout(f3, 380, title="Radlasten (o = kurvenaußen, i = innen)"), width="stretch")
    f4 = go.Figure()
    for G_, col, n in ((GB, C_B, "Baseline"), (GO, C_O, "Option")):
        for w, dash in (("front_o", "solid"), ("front_i", "dash"), ("rear_o", "dot"), ("rear_i", "dashdot")):
            f4.add_trace(go.Scatter(x=G_["ay"] / 9.81, y=G_["camber_" + w], name=f"{n} {w}", line=dict(color=col, dash=dash)))
    f4.update_xaxes(title_text="ay [g]"); f4.update_yaxes(title_text="Sturz zur Fahrbahn [°]")
    c4.plotly_chart(fig_layout(f4, 380, title="Sturz zur Fahrbahn"), width="stretch")

# ------------------------------------------------------------------ kinematics tab
with tabs[2]:
    SB, SO = RB["summary"], RO["summary"]
    c = st.columns(6)
    metric(c[0], "Rollzentrum vorne", SB["rc_front_mm"], SO["rc_front_mm"], "{:.2f}", " mm", "none")
    metric(c[1], "Rollzentrum hinten", SB["rc_rear_mm"], SO["rc_rear_mm"], "{:.2f}", " mm", "none")
    metric(c[2], "Radrate vorne", SB["wheelrate_front"], SO["wheelrate_front"], "{:.3f}", " N/mm", "none")
    metric(c[3], "Radrate hinten", SB["wheelrate_rear"], SO["wheelrate_rear"], "{:.3f}", " N/mm", "none")
    metric(c[4], "Wanksteifigkeit vorne", SB["K_roll_front"], SO["K_roll_front"], "{:.1f}", " Nmm/°", "none")
    metric(c[5], "Wanksteifigkeit hinten", SB["K_roll_rear"], SO["K_roll_rear"], "{:.1f}", " Nmm/°", "none")
    plots = [("camber", "Sturz [°]"), ("toe", "Spur [°] (+ Vorspur)"), ("rc_height", "Rollzentrum [mm]"),
             ("cp_y", "Aufstandspunkt y [mm]"), ("motion_ratio", "Übersetzung Dämpfer/Rad")]
    cols = st.columns(2)
    for i, (key, lab) in enumerate(plots):
        f = go.Figure()
        for R_, col, n in ((RB, C_B, "Baseline"), (RO, C_O, "Option")):
            for ax, dash in (("front", "solid"), ("rear", "dot")):
                cv = R_["vehicle"].ax[ax]["cm"].curves
                if key in cv:
                    f.add_trace(go.Scatter(x=cv["rel_travel"], y=cv[key], name=f"{n} {ax}", line=dict(color=col, dash=dash)))
        f.update_xaxes(title_text="Federweg ab Bodenfreiheit [mm] (+ = Einfedern)"); f.update_yaxes(title_text=lab)
        cols[i % 2].plotly_chart(fig_layout(f, 330), width="stretch")

# ------------------------------------------------------------------ tire tab
with tabs[3]:
    st.caption("Lastabhängigkeit p_load: < 0 degressiv (wie beim großen Rennreifen), 0 linear, > 0 progressiv. "
               "Diese Werte sollen in der kommenden Saison per Schlepptest und Kreisfahrt gefittet werden.")
    c1, c2 = st.columns(2)
    fz = np.linspace(0.3, 8, 80)
    f = go.Figure()
    for R_, col, n in ((RB, C_B, "Baseline"), (RO, C_O, "Option")):
        tire = R_["vehicle"].ax["front"]["tire"]
        f.add_trace(go.Scatter(x=fz, y=tire.mu_y(fz, tire.p["camber_opt_deg"]), name=f"{n} μ(Fz)", line=dict(color=col)))
        f.add_trace(go.Scatter(x=fz, y=tire.mu_y(fz, tire.p["camber_opt_deg"]) * fz, name=f"{n} Fy,max", yaxis="y2",
                               line=dict(color=col, dash="dot")))
    f.update_layout(yaxis2=dict(overlaying="y", side="right", title="Fy,max [N]"))
    f.update_xaxes(title_text="Radlast Fz [N]"); f.update_yaxes(title_text="μ")
    c1.plotly_chart(fig_layout(f, 380, title="Lastabhängigkeit (Vorderreifen, optimaler Sturz)"), width="stretch")
    a = np.linspace(0, 20, 200)
    f = go.Figure()
    for R_, col, n in ((RB, C_B, "Baseline"), (RO, C_O, "Option")):
        tire = R_["vehicle"].ax["front"]["tire"]
        for Fz, dash in ((2.0, "dot"), (3.5, "solid"), (5.5, "dash")):
            f.add_trace(go.Scatter(x=a, y=tire.fy(np.radians(a), Fz, tire.p["camber_opt_deg"]),
                                   name=f"{n} Fz={Fz} N", line=dict(color=col, dash=dash)))
    f.update_xaxes(title_text="Schräglaufwinkel [°]"); f.update_yaxes(title_text="Fy [N]")
    c2.plotly_chart(fig_layout(f, 380, title="Seitenkraft"), width="stretch")
    lean = np.linspace(-4, 6, 100)
    f = go.Figure()
    for R_, col, n in ((RB, C_B, "Baseline"), (RO, C_O, "Option")):
        tire = R_["vehicle"].ax["front"]["tire"]
        f.add_trace(go.Scatter(x=lean, y=tire.mu_y(tire.p["Fz0_N"], lean), name=n, line=dict(color=col)))
    f.update_xaxes(title_text="Neigung zur Kurveninnenseite [°] (kurvenaußen: −Sturz)"); f.update_yaxes(title_text="μ")
    st.plotly_chart(fig_layout(f, 320, title="Sturzeinfluss"), width="stretch")
