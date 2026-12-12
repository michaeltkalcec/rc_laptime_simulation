"""Parameter schema for the UI: (path, label, unit, step, min, max, format)."""

GROUPS = {
    "Fahrzeug": [
        ("vehicle.mass_kg", "Masse", "kg", 0.005, 1.2, 1.8, "%.3f"),
        ("vehicle.weight_front", "Gewichtsverteilung vorne", "-", 0.005, 0.40, 0.60, "%.3f"),
        ("vehicle.cg_height_mm", "Schwerpunkthöhe", "mm", 0.5, 10.0, 50.0, "%.1f"),
        ("vehicle.wheelbase_mm", "Radstand", "mm", 0.5, 240.0, 270.0, "%.1f"),
        ("vehicle.chassis_torsion_Nmm_per_deg", "Chassis-Torsionssteifigkeit", "Nmm/°", 5.0, 5.0, 1000.0, "%.0f"),
    ],
    "Vorderachse": [
        ("suspension.front.spring_N_per_mm", "Feder", "N/mm", 0.01, 0.1, 3.0, "%.2f"),
        ("suspension.front.arb_N_per_mm", "Stabi (Radrate)", "N/mm", 0.01, 0.0, 2.0, "%.2f"),
        ("suspension.front.ride_height_mm", "Bodenfreiheit", "mm", 0.1, 3.0, 9.0, "%.1f"),
        ("suspension.front.camber_deg", "Sturz", "°", 0.1, -5.0, 2.0, "%.1f"),
        ("suspension.front.toe_deg", "Spur (+ Vorspur)", "°", 0.1, -3.0, 3.0, "%.1f"),
        ("suspension.front.shim_lower_inner_mm", "RC-Shim Querlenker innen", "mm", 0.25, -3.0, 4.0, "%.2f"),
        ("suspension.front.shim_upper_inner_mm", "Shim Sturzstange innen", "mm", 0.25, -3.0, 6.0, "%.2f"),
        ("suspension.front.shim_upper_outer_mm", "Shim Sturzstange außen", "mm", 0.25, -3.0, 6.0, "%.2f"),
        ("suspension.front.shim_tierod_mm", "Bump-Steer-Shim", "mm", 0.25, -3.0, 4.0, "%.2f"),
    ],
    "Hinterachse": [
        ("suspension.rear.spring_N_per_mm", "Feder", "N/mm", 0.01, 0.1, 3.0, "%.2f"),
        ("suspension.rear.arb_N_per_mm", "Stabi (Radrate)", "N/mm", 0.01, 0.0, 2.0, "%.2f"),
        ("suspension.rear.ride_height_mm", "Bodenfreiheit", "mm", 0.1, 3.0, 9.0, "%.1f"),
        ("suspension.rear.camber_deg", "Sturz", "°", 0.1, -5.0, 2.0, "%.1f"),
        ("suspension.rear.toe_deg", "Spur (+ Vorspur)", "°", 0.1, -1.0, 5.0, "%.1f"),
        ("suspension.rear.shim_lower_inner_mm", "RC-Shim Querlenker innen", "mm", 0.25, -3.0, 4.0, "%.2f"),
        ("suspension.rear.shim_upper_inner_mm", "Shim Sturzstange innen", "mm", 0.25, -3.0, 6.0, "%.2f"),
        ("suspension.rear.shim_upper_outer_mm", "Shim Sturzstange außen", "mm", 0.25, -3.0, 6.0, "%.2f"),
    ],
    "Reifen": [
        ("tire.mu0", "Reibwert μ0", "-", 0.05, 0.5, 4.0, "%.2f"),
        ("tire.p_load", "Lastabhängigkeit p_load (<0 degr., >0 progr.)", "-", 0.05, -1.0, 1.0, "%.2f"),
        ("tire.Fz0_N", "Nennradlast Fz0", "N", 0.1, 1.0, 8.0, "%.1f"),
        ("tire.camber_opt_deg", "Optimale Neigung zur Kurveninnenseite", "°", 0.25, -3.0, 5.0, "%.2f"),
        ("tire.camber_sens_per_deg2", "Sturzempfindlichkeit", "1/°²", 0.002, 0.0, 0.1, "%.3f"),
        ("tire.c_alpha_per_rad", "Schräglaufsteifigkeit / Fz", "1/rad", 1.0, 5.0, 100.0, "%.0f"),
        ("tire.mu_x_ratio", "μx / μy", "-", 0.05, 0.5, 1.5, "%.2f"),
        ("tire.front_mu_scale", "Grip-Skalierung vorne", "-", 0.01, 0.5, 1.5, "%.2f"),
        ("tire.rear_mu_scale", "Grip-Skalierung hinten", "-", 0.01, 0.5, 1.5, "%.2f"),
        ("tire.radius_mm", "Reifenradius", "mm", 0.1, 28.0, 34.0, "%.1f"),
    ],
    "Antrieb & Akku": [
        ("powertrain.gear_ratio", "Gesamtübersetzung", "-", 0.05, 2.0, 10.0, "%.2f"),
        ("powertrain.Kv", "Kv", "U/min/V", 10.0, 1000.0, 8000.0, "%.0f"),
        ("powertrain.R_fit_ohm", "R Kalibrierterm", "Ω", 0.01, 0.0, 1.0, "%.3f"),
        ("powertrain.eta_drivetrain", "Wirkungsgrad Antriebsstrang", "-", 0.01, 0.5, 1.0, "%.2f"),
        ("powertrain.CdA_m2", "CdA", "m²", 0.001, 0.0, 0.05, "%.3f"),
        ("powertrain.crr", "Rollwiderstand", "-", 0.005, 0.0, 0.2, "%.3f"),
        ("battery.voltage_V", "Akkuspannung (Leerlauf)", "V", 0.05, 6.0, 8.6, "%.2f"),
        ("battery.duty", "Leistungslimit (PWM)", "-", 0.05, 0.3, 1.0, "%.2f"),
        ("battery.capacity_mAh", "Akkukapazität", "mAh", 100.0, 2000.0, 8000.0, "%.0f"),
    ],
}


def get(d, path):
    for k in path.split("."):
        d = d[k]
    return d


def put(d, path, val):
    keys = path.split(".")
    for k in keys[:-1]:
        d = d.setdefault(k, {})
    d[keys[-1]] = val
