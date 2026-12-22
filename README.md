# Control Robusto $H_\infty$ para Sistema de Levitación Magnética (Maglev)

Modelado matemático, linealización en espacio de estados, síntesis de un **controlador robusto $H_\infty$ mediante sensibilidad mixta (`mixsyn`)** y **simulación física no lineal (`ode45`)** en **MATLAB** para un sistema de levitación magnética sujeto a perturbaciones paramétricas (+10% en masa).

---

## Arquitectura del Lazo Cerrado

```mermaid
flowchart LR
    R["Referencia x₀\n(equilibrio)"] --> E(("+ / −"))
    E -->|"error e(t)"| K["Controlador Robusto H∞\nK(s) · mixsyn(G, W₁, W₂, W₃)"]
    K -->|"u_Δ(t) + u₀"| SAT["Actuador\n(u ≥ 0 V)"]
    SAT --> P["Planta No Lineal Maglev\nFm = kf · (i / x)²\node45"]
    D["Perturbación\n+10% masa (m)"] --> P
    P -->|"posición x(t)"| E
```

---

## Parámetros del Modelo Físico

| Parámetro | Símbolo | Valor |
| :--- | :---: | :---: |
| Masa nominal | `m` | `0.05 kg` |
| Gravedad | `g` | `9.8 m/s²` |
| Resistencia de bobina | `R` | `10 Ω` |
| Inductancia de bobina | `L` | `0.060 H` |
| Constante de fuerza magnética | `kf` | `0.0049 H·m` |
| Ganancia del amplificador | `ka` | `1` |

---

## Estructura del Repositorio

```text
maglev-h-infinity-robust-control/
├── matlab/
│   ├── maglev_hinf_control.m                # Versión final: acción integral + perturbación programable (ode45)
│   └── maglev_hinf_base.m                   # Versión base: linealización, verificación S/T y simulación no lineal
└── docs/
    └── Reporte_Control_Robusto_Hinf_Maglev.pdf  # Documentación técnica y justificación de gráficas
```

---

## Cómo Ejecutar

Requisitos: **MATLAB** con **Control System Toolbox** y **Robust Control Toolbox**.

1. Abre MATLAB en la carpeta `matlab/`.
2. Ejecuta `maglev_hinf_control.m` (o `maglev_hinf_base.m`) para calcular el punto de equilibrio $(i_0, u_0)$, sintetizar el controlador $K(s)$ vía `mixsyn`, verificar los criterios de sensibilidad ($S, T, 1/W_1, 1/W_3$) y obtener la respuesta física no lineal ante perturbación de carga.

---

## Autor
**José Carlos De La Garza Paz** · Ingeniería Mecatrónica (TecNM / ITM) · `jcdelagarza.ing@gmail.com`
