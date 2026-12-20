import math
import tkinter as tk
from tkinter import ttk, messagebox
import serial
from collections import deque
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

PUERTO = "COM5"
BAUDRATE = 115200

# Dimensiones reales de los eslabones en mm
L1 = 157.24
L2 = 149.99
L3 = 58.56

OFFSET_Q2 = 0.0
OFFSET_Q3 = 0.0

# Topes mecanicos de seguridad en grados (min, max)
LIMITES_Q1 = (-90.0, 90.0)
LIMITES_Q2 = (-45.0, 90.0)
LIMITES_Q3 = (-90.0, 90.0)

# Objetivo y tolerancia de Home (deben coincidir con main.c)
COORD_HOME = [0.0, 0.0, 0.0]
TOLERANCIA_HOME = 3.0

DT = 0.1  # Telemetria cada 100 ms

error_puerto = ""
try:
    ser = serial.Serial(PUERTO, BAUDRATE, timeout=0.02)
except Exception as e:
    error_puerto = str(e)
    print(f"No se pudo abrir {PUERTO}: {e}")
    ser = None

MAX_PUNTOS = 100
datos = [
    {
        "pv":  deque([0.0] * MAX_PUNTOS, maxlen=MAX_PUNTOS),
        "sp":  deque([0.0] * MAX_PUNTOS, maxlen=MAX_PUNTOS),
        "err": deque([0.0] * MAX_PUNTOS, maxlen=MAX_PUNTOS),
        "pwm": deque([0.0] * MAX_PUNTOS, maxlen=MAX_PUNTOS),
    }
    for _ in range(3)
]

q_anterior = [0.0, 0.0, 0.0]
estado_encendido = False
estado_homed = False
modo_msp = 0
en_free_drive = False
tramas_recibidas = 0

def cinematica_directa(q1_deg, q2_deg, q3_deg):
    q1 = math.radians(q1_deg)
    q2 = math.radians(q2_deg + OFFSET_Q2)
    q3 = math.radians(q3_deg + OFFSET_Q3)

    r = L2 * math.cos(q2) + L3 * math.cos(q2 + q3)
    x = r * math.cos(q1)
    y = r * math.sin(q1)
    z = L1 + L2 * math.sin(q2) + L3 * math.sin(q2 + q3)
    return x, y, z

def calcular_jacobiana_velocidades(q_deg, q_prev_deg):
    dq1 = math.radians(q_deg[0] - q_prev_deg[0]) / DT
    dq2 = math.radians(q_deg[1] - q_prev_deg[1]) / DT
    dq3 = math.radians(q_deg[2] - q_prev_deg[2]) / DT

    q1 = math.radians(q_deg[0])
    q2 = math.radians(q_deg[1] + OFFSET_Q2)
    q3 = math.radians(q_deg[2] + OFFSET_Q3)

    s1, c1 = math.sin(q1), math.cos(q1)
    s2, c2 = math.sin(q2), math.cos(q2)
    s23, c23 = math.sin(q2 + q3), math.cos(q2 + q3)

    r = L2 * c2 + L3 * c23
    h = L2 * s2 + L3 * s23

    vx = (-r * s1) * dq1 + (-h * c1) * dq2 + (-L3 * s23 * c1) * dq3
    vy = ( r * c1) * dq1 + (-h * s1) * dq2 + (-L3 * s23 * s1) * dq3
    vz = ( 0.0   ) * dq1 + ( r     ) * dq2 + ( L3 * c23     ) * dq3

    v_total = math.sqrt(vx**2 + vy**2 + vz**2)
    return dq1, dq2, dq3, vx, vy, vz, v_total

def calcular_velocidades_cm(q_deg, dq1, dq2, dq3):
    q1 = math.radians(q_deg[0])
    q2 = math.radians(q_deg[1] + OFFSET_Q2)
    q3 = math.radians(q_deg[2] + OFFSET_Q3)

    s1, c1 = math.sin(q1), math.cos(q1)
    s2, c2 = math.sin(q2), math.cos(q2)
    s23, c23 = math.sin(q2 + q3), math.cos(q2 + q3)

    v1x = (63.99 * s1 - 40.38 * c1) * dq1
    v1y = (-63.99 * c1 - 40.38 * s1) * dq1
    v1 = math.hypot(v1x, v1y)

    a2 = 11.59 * c2 - 0.79 * s2
    b2 = -11.59 * s2 - 0.79 * c2
    v2x = (-a2 * s1 + 3.72 * c1) * dq1 + (b2 * c1) * dq2
    v2y = ( a2 * c1 + 3.72 * s1) * dq1 + (b2 * s1) * dq2
    v2z = a2 * dq2
    v2 = math.sqrt(v2x**2 + v2y**2 + v2z**2)

    v3x = (-11.77 * s1 * c23 - 0.90 * c1 - 149.99 * s1 * c2) * dq1 \
        + (-11.77 * c1 * s23 - 149.99 * c1 * s2) * dq2 \
        + (-11.77 * c1 * s23) * dq3
    v3y = ( 11.77 * c1 * c23 - 0.90 * s1 + 149.99 * c1 * c2) * dq1 \
        + (-11.77 * s1 * s23 - 149.99 * s1 * s2) * dq2 \
        + (-11.77 * s1 * s23) * dq3
    v3z = (11.77 * c23 + 149.99 * c2) * dq2 + (11.77 * c23) * dq3
    v3 = math.sqrt(v3x**2 + v3y**2 + v3z**2)

    return v1, v2, v3

def enviar_comando(cmd):
    if ser and ser.is_open:
        try:
            ser.write((cmd + "\n").encode("utf-8"))
        except Exception as e:
            lbl_estado.config(text=f"Error serial al enviar: {e}", foreground="red")
    print("Enviado:", cmd)

def actualizar_leds():
    if estado_encendido:
        canvas_leds.itemconfig(led_rojo, fill="#5c2b2b", outline="#3d1c1c")
        canvas_leds.itemconfig(led_verde, fill="#00e676", outline="#1b5e20")
    else:
        canvas_leds.itemconfig(led_rojo, fill="#ff1744", outline="#8e0000")
        canvas_leds.itemconfig(led_verde, fill="#2e4a36", outline="#1b2e20")

def actualizar_botones():
    actualizar_leds()
    if not estado_encendido:
        btn_encender.config(state=tk.NORMAL)
        btn_home.config(state=tk.DISABLED)
        btn_helice.config(state=tk.DISABLED)
        btn_free.config(state=tk.DISABLED)
        btn_enviar.config(state=tk.DISABLED)
    elif not estado_homed:
        btn_encender.config(state=tk.DISABLED)
        btn_home.config(state=tk.NORMAL)
        btn_helice.config(state=tk.DISABLED)
        btn_free.config(state=tk.DISABLED)
        btn_enviar.config(state=tk.DISABLED)
    else:
        btn_encender.config(state=tk.DISABLED)
        btn_home.config(state=tk.NORMAL)
        btn_helice.config(state=tk.NORMAL)
        btn_free.config(state=tk.NORMAL)
        btn_enviar.config(state=tk.NORMAL if en_free_drive else tk.DISABLED)

def actualizar_faltante_home(q_actual):
    etiquetas = ["M1 (Base)", "M2 (Hombro)", "M3 (Codo)"]
    for i in range(3):
        falta = COORD_HOME[i] - q_actual[i]
        dist = abs(falta)
        if dist <= TOLERANCIA_HOME:
            lbls_home[i].config(
                text=f"{etiquetas[i]}: falta {dist:4.1f}° (OK en Home)",
                foreground="green"
            )
        else:
            lbls_home[i].config(
                text=f"{etiquetas[i]}: falta {falta:+5.1f}° (PV: {q_actual[i]:.1f}°)",
                foreground="darkorange"
            )

def encender_sistema():
    global estado_encendido, estado_homed, en_free_drive
    enviar_comando("M,E")
    estado_encendido = True
    estado_homed = False
    en_free_drive = False
    lbl_estado.config(text="Estado: ENCENDIDO (Presiona HOME para continuar)", foreground="darkorange")
    actualizar_botones()

def volver_a_home():
    global en_free_drive
    enviar_comando("M,R")
    en_free_drive = False
    lbl_estado.config(text="Estado: YENDO A HOME...", foreground="purple")
    actualizar_botones()

def activar_helice():
    global en_free_drive
    enviar_comando("M,H")
    en_free_drive = False
    lbl_estado.config(text="Estado: MODO HÉLICE (4 vueltas -> Home)", foreground="blue")
    actualizar_botones()

def activar_free_drive():
    global en_free_drive
    enviar_comando("M,F")
    en_free_drive = True
    lbl_estado.config(text="Estado: FREE DRIVE (Ingresa q1, q2, q3 en grados)", foreground="green")
    actualizar_botones()

def paro_emergencia():
    global estado_encendido, estado_homed, en_free_drive
    enviar_comando("M,S")
    estado_encendido = False
    estado_homed = False
    en_free_drive = False
    lbl_estado.config(text="Estado: PARO DE EMERGENCIA (Presiona SW1 o ENCENDER)", foreground="red")
    actualizar_botones()

def enviar_angulos():
    try:
        q1 = float(entry_q1.get())
        q2 = float(entry_q2.get())
        q3 = float(entry_q3.get())
    except ValueError:
        lbl_estado.config(text="Error: ingresa solo números en q1, q2 y q3", foreground="red")
        messagebox.showwarning("Dato inválido", "Ingresa únicamente valores numéricos en q1, q2 y q3.")
        return

    errores = []
    if not (LIMITES_Q1[0] <= q1 <= LIMITES_Q1[1]):
        errores.append(f"- q1 = {q1:.1f}° (rango permitido: {LIMITES_Q1[0]:.0f}° a {LIMITES_Q1[1]:.0f}°)")
    if not (LIMITES_Q2[0] <= q2 <= LIMITES_Q2[1]):
        errores.append(f"- q2 = {q2:.1f}° (rango permitido: {LIMITES_Q2[0]:.0f}° a {LIMITES_Q2[1]:.0f}°)")
    if not (LIMITES_Q3[0] <= q3 <= LIMITES_Q3[1]):
        errores.append(f"- q3 = {q3:.1f}° (rango permitido: {LIMITES_Q3[0]:.0f}° a {LIMITES_Q3[1]:.0f}°)")

    if errores:
        detalle = "\n".join(errores)
        lbl_estado.config(text="AVISO: No se puede mover, ángulo(s) fuera de los límites mecánicos", foreground="red")
        messagebox.showwarning(
            "Límite mecánico excedido",
            f"No se puede realizar este movimiento porque excede los límites del robot:\n\n{detalle}"
        )
        return

    x, y, z = cinematica_directa(q1, q2, q3)
    lbl_estado.config(text="Estado: FREE DRIVE (Ángulos enviados)", foreground="green")
    lbl_posicion.config(
        text=f"Objetivo -> q1: {q1:.1f}°  q2: {q2:.1f}°  q3: {q3:.1f}°   |   Posición (CD): X={x:.1f} mm, Y={y:.1f} mm, Z={z:.1f} mm"
    )
    enviar_comando(f"G,{q1:.1f},{q2:.1f},{q3:.1f}")

root = tk.Tk()
root.title("Control Robot RRR - Tiva TM4C123G")

frame_top = ttk.Frame(root, padding=10)
frame_top.pack(side=tk.TOP, fill=tk.X)

btn_encender = tk.Button(
    frame_top, text="ENCENDER", command=encender_sistema,
    bg="#2e7d32", fg="white", font=("Arial", 10, "bold"), padx=10, pady=3
)
btn_encender.grid(row=0, column=0, padx=5)

btn_home = ttk.Button(frame_top, text="Volver a Home", command=volver_a_home, state=tk.DISABLED)
btn_home.grid(row=0, column=1, padx=5)

btn_helice = ttk.Button(frame_top, text="Modo Hélice", command=activar_helice, state=tk.DISABLED)
btn_helice.grid(row=0, column=2, padx=5)

btn_free = ttk.Button(frame_top, text="Modo Free Drive", command=activar_free_drive, state=tk.DISABLED)
btn_free.grid(row=0, column=3, padx=5)

btn_paro = tk.Button(
    frame_top, text="PARO DE EMERGENCIA", command=paro_emergencia,
    bg="#d32f2f", fg="white", font=("Arial", 10, "bold"), padx=10, pady=3
)
btn_paro.grid(row=0, column=4, padx=12)

frame_leds = ttk.LabelFrame(frame_top, text="Indicador de Paro", padding=(8, 2))
frame_leds.grid(row=0, column=5, columnspan=2, padx=8, sticky="e")

canvas_leds = tk.Canvas(frame_leds, width=155, height=30, highlightthickness=0)
canvas_leds.pack()
led_rojo = canvas_leds.create_oval(6, 5, 26, 25, width=2)
canvas_leds.create_text(50, 15, text="PARO", font=("Arial", 8, "bold"))
led_verde = canvas_leds.create_oval(82, 5, 102, 25, width=2)
canvas_leds.create_text(130, 15, text="ACTIVO", font=("Arial", 8, "bold"))

lbl_estado = ttk.Label(frame_top, text="Estado: APAGADO (Presiona ENCENDER o SW1)", font=("Arial", 10, "bold"))
lbl_estado.grid(row=1, column=0, columnspan=5, pady=(8, 4), sticky="w")

texto_tel_inicial = f"Telemetría {PUERTO}: SIN DATOS" if ser else f"Error {PUERTO}: no disponible"
lbl_telemetria = ttk.Label(frame_top, text=texto_tel_inicial, foreground="red", font=("Arial", 9, "bold"))
lbl_telemetria.grid(row=1, column=5, columnspan=2, pady=(8, 4), sticky="e")

ttk.Label(frame_top, text="Free Drive (°) -> q1 [-90, 90]:").grid(row=2, column=0, pady=5, sticky="e")
entry_q1 = ttk.Entry(frame_top, width=8)
entry_q1.insert(0, "0.0")
entry_q1.grid(row=2, column=1, sticky="w")

ttk.Label(frame_top, text="q2 [-45, 90]:").grid(row=2, column=2, sticky="e")
entry_q2 = ttk.Entry(frame_top, width=8)
entry_q2.insert(0, "0.0")
entry_q2.grid(row=2, column=3, sticky="w")

ttk.Label(frame_top, text="q3 [-90, 90]:").grid(row=2, column=4, sticky="e")
entry_q3 = ttk.Entry(frame_top, width=8)
entry_q3.insert(0, "0.0")
entry_q3.grid(row=2, column=5, sticky="w")

btn_enviar = ttk.Button(frame_top, text="Mover a (q1, q2, q3)", command=enviar_angulos, state=tk.DISABLED)
btn_enviar.grid(row=2, column=6, padx=10)

lbl_posicion = ttk.Label(frame_top, text="Objetivo -> q1: 0.0°  q2: 0.0°  q3: 0.0°   |   Posición (CD): X=208.6 mm, Y=0.0 mm, Z=157.2 mm")
lbl_posicion.grid(row=3, column=0, columnspan=7, pady=(2, 4), sticky="w")

# Panel de distancia restante hacia Home (tolerancia +/- 3 grados)
frame_home = ttk.LabelFrame(root, text="Distancia restante para llegar a Home (0°, 0°, 0° | Tolerancia ±3°)", padding=8)
frame_home.pack(side=tk.TOP, fill=tk.X, padx=10, pady=(0, 4))

lbl_home_m1 = ttk.Label(frame_home, text="M1 (Base): sin lectura", width=32, font=("Arial", 9, "bold"))
lbl_home_m2 = ttk.Label(frame_home, text="M2 (Hombro): sin lectura", width=32, font=("Arial", 9, "bold"))
lbl_home_m3 = ttk.Label(frame_home, text="M3 (Codo): sin lectura", width=32, font=("Arial", 9, "bold"))
lbls_home = [lbl_home_m1, lbl_home_m2, lbl_home_m3]

lbl_home_m1.grid(row=0, column=0, padx=6, sticky="w")
lbl_home_m2.grid(row=0, column=1, padx=6, sticky="w")
lbl_home_m3.grid(row=0, column=2, padx=6, sticky="w")

frame_vel = ttk.LabelFrame(root, text="Velocidades (Jacobiana y Centros de Masa en tiempo real)", padding=8)
frame_vel.pack(side=tk.TOP, fill=tk.X, padx=10, pady=4)

lbl_dq1 = ttk.Label(frame_vel, text="q̇1: 0.00 rad/s", width=16)
lbl_dq2 = ttk.Label(frame_vel, text="q̇2: 0.00 rad/s", width=16)
lbl_dq3 = ttk.Label(frame_vel, text="q̇3: 0.00 rad/s", width=16)

lbl_vx  = ttk.Label(frame_vel, text="ẋ: 0.0 mm/s", width=16)
lbl_vy  = ttk.Label(frame_vel, text="ẏ: 0.0 mm/s", width=16)
lbl_vz  = ttk.Label(frame_vel, text="ż: 0.0 mm/s", width=16)
lbl_v   = ttk.Label(frame_vel, text="Rapidez (v): 0.0 mm/s", font=("Arial", 9, "bold"), width=22)

lbl_vcm1 = ttk.Label(frame_vel, text="vCM1: 0.0 mm/s", width=18)
lbl_vcm2 = ttk.Label(frame_vel, text="vCM2: 0.0 mm/s", width=18)
lbl_vcm3 = ttk.Label(frame_vel, text="vCM3: 0.0 mm/s", width=18)

lbl_dq1.grid(row=0, column=0, padx=5, sticky="w")
lbl_dq2.grid(row=0, column=1, padx=5, sticky="w")
lbl_dq3.grid(row=0, column=2, padx=5, sticky="w")

lbl_vx.grid(row=1, column=0, padx=5, pady=(4, 0), sticky="w")
lbl_vy.grid(row=1, column=1, padx=5, pady=(4, 0), sticky="w")
lbl_vz.grid(row=1, column=2, padx=5, pady=(4, 0), sticky="w")
lbl_v.grid(row=1, column=3, padx=10, pady=(4, 0), sticky="w")

lbl_vcm1.grid(row=2, column=0, padx=5, pady=(4, 0), sticky="w")
lbl_vcm2.grid(row=2, column=1, padx=5, pady=(4, 0), sticky="w")
lbl_vcm3.grid(row=2, column=2, padx=5, pady=(4, 0), sticky="w")

motor_sel = tk.IntVar(value=3)
frame_sel = ttk.Frame(root, padding=(10, 4))
frame_sel.pack(side=tk.TOP, fill=tk.X)

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 4.4), sharex=True)

colores = ["tab:blue", "tab:orange", "tab:green"]
nombres = ["M1", "M2", "M3"]

lineas_pv  = []
lineas_sp  = []
lineas_err = []
lineas_pwm = []

for i in range(3):
    l_pv,  = ax1.plot(datos[i]["pv"],  color=colores[i], label=f"{nombres[i]} PV")
    l_sp,  = ax1.plot(datos[i]["sp"],  color=colores[i], linestyle="--", alpha=0.55, label=f"{nombres[i]} SP")
    l_err, = ax2.plot(datos[i]["err"], color=colores[i], linestyle=":",  alpha=0.85, label=f"{nombres[i]} Error")
    l_pwm, = ax2.plot(datos[i]["pwm"], color=colores[i], label=f"{nombres[i]} PWM")
    lineas_pv.append(l_pv)
    lineas_sp.append(l_sp)
    lineas_err.append(l_err)
    lineas_pwm.append(l_pwm)

ax1.set_ylim(-120, 120)
ax1.set_ylabel("Grados")
ax1.grid(True)

ax2.set_ylim(-270, 270)
ax2.set_ylabel("Error / PWM")
ax2.set_xlabel("Muestras (cada 100 ms)")
ax2.grid(True)

def cambiar_vista():
    sel = motor_sel.get()
    for i in range(3):
        visible = (sel == 3) or (sel == i)
        lineas_pv[i].set_visible(visible)
        lineas_sp[i].set_visible(visible)
        lineas_err[i].set_visible(visible)
        lineas_pwm[i].set_visible(visible)

    h1 = [l for l in (lineas_pv + lineas_sp) if l.get_visible()]
    h2 = [l for l in (lineas_pwm + lineas_err) if l.get_visible()]
    ax1.legend(handles=h1, loc="upper right", ncol=3 if sel == 3 else 2, fontsize=8)
    ax2.legend(handles=h2, loc="upper right", ncol=3 if sel == 3 else 2, fontsize=8)
    canvas.draw_idle()

ttk.Label(frame_sel, text="Ver gráficas de:").pack(side=tk.LEFT, padx=5)
ttk.Radiobutton(frame_sel, text="Todos (3 motores)", variable=motor_sel, value=3, command=cambiar_vista).pack(side=tk.LEFT, padx=5)
ttk.Radiobutton(frame_sel, text="Motor 1 (Base)",    variable=motor_sel, value=0, command=cambiar_vista).pack(side=tk.LEFT, padx=5)
ttk.Radiobutton(frame_sel, text="Motor 2 (Hombro)",  variable=motor_sel, value=1, command=cambiar_vista).pack(side=tk.LEFT, padx=5)
ttk.Radiobutton(frame_sel, text="Motor 3 (Codo)",    variable=motor_sel, value=2, command=cambiar_vista).pack(side=tk.LEFT, padx=5)

fig.tight_layout()
canvas = FigureCanvasTkAgg(fig, master=root)
canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

def actualizar_grafica():
    global estado_encendido, estado_homed, modo_msp, en_free_drive, q_anterior, tramas_recibidas

    leidos = 0
    while ser and ser.is_open and ser.in_waiting > 0 and leidos < 5:
        leidos += 1
        try:
            linea = ser.readline().decode("utf-8", errors="ignore").strip()
            partes = linea.split(",")
            if len(partes) == 15:
                tramas_recibidas += 1
                lbl_telemetria.config(
                    text=f"Telemetría {PUERTO}: OK ({tramas_recibidas} tramas)",
                    foreground="green"
                )

                vals = [float(x) for x in partes[:12]]
                q_actual = [vals[0], vals[4], vals[8]]

                for i in range(3):
                    datos[i]["pv"].append(vals[i * 4 + 0])
                    datos[i]["sp"].append(vals[i * 4 + 1])
                    datos[i]["err"].append(vals[i * 4 + 2])
                    datos[i]["pwm"].append(vals[i * 4 + 3])

                actualizar_faltante_home(q_actual)

                dq1, dq2, dq3, vx, vy, vz, v_tot = calcular_jacobiana_velocidades(q_actual, q_anterior)
                vcm1, vcm2, vcm3 = calcular_velocidades_cm(q_actual, dq1, dq2, dq3)
                q_anterior = q_actual

                lbl_dq1.config(text=f"q̇1: {dq1:6.2f} rad/s")
                lbl_dq2.config(text=f"q̇2: {dq2:6.2f} rad/s")
                lbl_dq3.config(text=f"q̇3: {dq3:6.2f} rad/s")
                lbl_vx.config(text=f"ẋ: {vx:7.1f} mm/s")
                lbl_vy.config(text=f"ẏ: {vy:7.1f} mm/s")
                lbl_vz.config(text=f"ż: {vz:7.1f} mm/s")
                lbl_v.config(text=f"Rapidez (v): {v_tot:7.1f} mm/s")
                lbl_vcm1.config(text=f"vCM1: {vcm1:6.1f} mm/s")
                lbl_vcm2.config(text=f"vCM2: {vcm2:6.1f} mm/s")
                lbl_vcm3.config(text=f"vCM3: {vcm3:6.1f} mm/s")

                enc_msp = (partes[12] == "1")
                hom_msp = (partes[13] == "1")
                m_msp   = int(partes[14])

                if enc_msp != estado_encendido or hom_msp != estado_homed or m_msp != modo_msp:
                    estado_encendido = enc_msp
                    estado_homed = hom_msp
                    modo_msp = m_msp
                    en_free_drive = (modo_msp == 1)

                    if not estado_encendido:
                        lbl_estado.config(text="Estado: PARO DE EMERGENCIA (Presiona SW1 o ENCENDER)", foreground="red")
                    elif modo_msp == 3:
                        lbl_estado.config(text="Estado: YENDO A HOME...", foreground="purple")
                    elif modo_msp == 2:
                        lbl_estado.config(text="Estado: MODO HÉLICE (4 vueltas -> Home)", foreground="blue")
                    elif modo_msp == 1:
                        lbl_estado.config(text="Estado: FREE DRIVE (Ingresa q1, q2, q3 en grados)", foreground="green")
                    elif estado_homed:
                        lbl_estado.config(text="Estado: HOME COMPLETADO (Listo para operar)", foreground="green")
                    else:
                        lbl_estado.config(text="Estado: ENCENDIDO (Presiona HOME para continuar)", foreground="darkorange")

                    actualizar_botones()
        except Exception:
            pass

    for i in range(3):
        if lineas_pv[i].get_visible():
            lineas_pv[i].set_ydata(datos[i]["pv"])
            lineas_sp[i].set_ydata(datos[i]["sp"])
            lineas_err[i].set_ydata(datos[i]["err"])
            lineas_pwm[i].set_ydata(datos[i]["pwm"])

    canvas.draw_idle()
    root.after(50, actualizar_grafica)

actualizar_botones()
cambiar_vista()
actualizar_grafica()
root.mainloop()
