# TCC
Este projeto é baseado em um controle de enxame de drone em duas camadas. na primeira camada de hardware usamos px4-autopilot
a qual possui todas as funcionalidades para o funcionamento individual de cada drone.Na camad de middleware usamos 
o ros2 para comunicação individual.A dinamica adotada para o enxame , é a mestre escravo que torna o drone mestre mais 
poderoso em questão de hardware.A ideia é que só o drone mestre use Ros2 e os escravos usem microros, com um controle 
mais autoral.Para um enxame mestre-escravo funcionar sem virar "queda coletiva", a divisão precisa obedecer a uma regra simples: 
o escravo é dono da física local (estabilização, leitura de sensores e segurança); o mestre é dono da geometria global (coordenação, metas e supervisão).

## Escopo Inicial (MVP)
### Incluso
- Arquitetura mestre-seguidor com controle local independente nos seguidores
- Comunicação via WLAN/micro-ROS com heartbeat em duas camadas (FreeRTOS + ROS)
- Máquina de estados (FSM) para inicialização, operação nominal e failsafe/contingência
- MPC centralizado gerando referências simples (ex.: offsets fixos / *waypoints* básicos)

### Fora do escopo inicial
- Eleição dinâmica de novo mestre (split-brain / consenso distribuído)
- Trajetórias dinâmicas, replanejamento e formas geométricas adaptativas/reconfiguráveis
- Operação em ambiente externo com obstáculos dinâmicos ou vento severo
- Otimização final de hardware/BOM

# Arquitetura de Enxame Mestre-Escravo com RTOS (FreeRTOS), RMS e Failsafe Local

> Contexto: nó escravo embarcado (ESP32 + GY-521/MPU-6050 + magnetômetro + micro-ROS) operando em conjunto com um mestre (ground station / nó líder), com foco em determinismo temporal, isolamento de falhas e autonomia mínima de sobrevivência.

---

## 1. Divisão de Responsabilidades (Mestre vs. Escravo)

Regra central: **o escravo é dono da física local** (aquisição, atitude mínima e segurança); **o mestre é dono da geometria global** (coordenação, metas e supervisão).

| Camada / Função | Escravo (MCU / Nó Embarcado) | Mestre (Ground Station / Nó Líder) | Enlace / Cadência Típica |
| :--- | :--- | :--- | :--- |
| **Aquisição de sensores** | Lê IMU (GY-521), magnetômetro e telemetria bruta/filtrada. | Não acessa barramento direto; consome amostras/estados. | Alta taxa local (100–500 Hz) |
| **Atitude e estabilização** | **Obrigatório:** malha interna local (roll/pitch/rate) + AHRS mínimo. | Nunca fecha malha de atitude à distância. | Local / determinística |
| **Observador de estados** | Estima atitude local (evita *drift* curto) e detecta falhas de sensor/link. | Observador global de enxame (fusão multi-robô, *offsets*, logs). | 10–50 Hz (conforme enlace) |
| **Navegação / posição** | Executa comandos de velocidade/posição; evita colisão local se houver sensor. | Calcula rotas, *waypoints*, alocação de papéis e *deconfliction*. | 1–10 Hz |
| **Failsafe e segurança** | **Autônomo:** *hover* estável (se possível), descida controlada ou corte. | Envia *abort*/RTL global, mas **não** é pré-requisito para pousar. | *Heartbeat* (1–5 Hz) |

---

## 2. Prioridades de Tempo Real (Rate Monotonic - RMS)

No **Rate Monotonic Scheduling (RMS)**, quanto menor o período, maior a prioridade. Segurança e malha física nunca ficam atrás de comunicação com o mestre.

| Prioridade (maior → menor) | Tarefa | Período / Cadência | Papel no Enxame |
| :--- | :--- | :--- | :--- |
| **P4 (mais alta)** | `taskStateMachine` / `TaskSafetyFailsafe` | ~20 ms (50 Hz) ou evento | Avalia *heartbeat*, falhas I2C, WCET e transições de failsafe. |
| **P3** | `TaskSensorFusion` | 5–20 ms (50–200 Hz) | Lê IMU/magnetômetro (com mutex de barramento) e atualiza atitude. |
| **P2** | `TaskControlLocal` | 10–20 ms (50–100 Hz) | Fecha malha interna / aplica referência do mestre ou *holdover*. |
| **P1** | `TaskCommsMaster` | 50–200 ms (5–20 Hz) | Publica estado/métricas no micro-ROS e recebe comandos/*heartbeat*. |
| **P0 (mais baixa)** | `TaskDiagTelemetry` | 500–1000 ms (1–2 Hz) | Publica `last_us`, `max_us`, estado atual e diagnósticos. |

### Regras de ouro para RMS + micro-ROS
* **Não bloquear P4/P3/P2 no transporte:** `rcl_publish()` e leitura do agente ficam em P1 (e, se possível, em núcleo separado).
* **Cadência periódica:** preferir `vTaskDelayUntil()` em vez de `vTaskDelay()` nas tarefas periódicas.
* **Seções críticas curtas:** proteger apenas cópia de structs/variáveis com mutexes dedicados (ex.: `dataMutex`, `rosMutex`, `g_stateMutex`), evitando `portMAX_DELAY` em caminhos de segurança.
* **Canal serial isolado:** quando o micro-ROS usar `Serial` como transporte, não misturar `Serial.print()` de debug no mesmo barramento.

---

# Modelo Matemático do Drone (Quadricóptero em X)

> Formulação Newton-Euler para simulação (SIL), projeto de observador de estados (AHRS / EKF) e testes individuais por eixo antes da montagem final do frame.

---

## 1. Vetores de Estado e Convenção

* **Posição no referencial inercial (mundo):** $\mathbf{p} = \begin{bmatrix} x & y & z \end{bmatrix}^T$
* **Velocidade linear (mundo):** $\mathbf{v} = \begin{bmatrix} \dot{x} & \dot{y} & \dot{z} \end{bmatrix}^T$
* **Atitude (ângulos de Euler: roll, pitch, yaw):** $\boldsymbol{\eta} = \begin{bmatrix} \phi & \theta & \psi \end{bmatrix}^T$
* **Velocidade angular no corpo (IMU):** $\boldsymbol{\omega}_b = \begin{bmatrix} p & q & r \end{bmatrix}^T$

---

## 2. Cinemática (Corpo $\leftrightarrow$ Mundo)

### Rotação corpo $\rightarrow$ mundo ($\mathbf{R}_b^w$)
Convenção ZYX ($\psi$, $\theta$, $\phi$), onde $c = \cos$ e $s = \sin$:

$$\mathbf{R}_b^w =
\begin{bmatrix}
c\psi c\theta & c\psi s\theta s\phi - s\psi c\phi & c\psi s\theta c\phi + s\psi s\phi \\
s\psi c\theta & s\psi s\theta s\phi + c\psi c\phi & s\psi s\theta c\phi - c\psi s\phi \\
-s\theta & c\theta s\phi & c\theta c\phi
\end{bmatrix}$$

### Taxa de Euler a partir do giroscópio

$$\dot{\boldsymbol{\eta}} = \mathbf{W}(\phi,\theta)\,\boldsymbol{\omega}_b, \qquad
\mathbf{W} =
\begin{bmatrix}
1 & \sin\phi\tan\theta & \cos\phi\tan\theta \\
0 & \cos\phi & -\sin\phi \\
0 & \frac{\sin\phi}{\cos\theta} & \frac{\cos\phi}{\cos\theta}
\end{bmatrix}$$

---

## 3. Dinâmica Translacional (Posição e Empuxo)

Com massa total $m$, gravidade $g$, empuxo total $T = \sum_{i=1}^{4} f_i$ (eixo $z$ positivo para cima no mundo) e matriz de arrasto linear $\mathbf{D}_t = \operatorname{diag}(d_x, d_y, d_z)$:

$$m\ddot{\mathbf{p}} =
\begin{bmatrix} 0 \\ 0 \\ -mg \end{bmatrix}
+ \mathbf{R}_b^w \begin{bmatrix} 0 \\ 0 \\ T \end{bmatrix}
- \mathbf{D}_t \dot{\mathbf{p}}$$

> **Nota de observabilidade:** sem sensores de referência de posição/altitude (barômetro, ToF, GNSS, etc.), a integração de $\ddot{\mathbf{p}}$ a partir apenas da IMU diverge rapidamente em regime permanente.

---

## 4. Dinâmica Rotacional (Euler)

Com tensor de inércia diagonal aproximado $\mathbf{J} = \operatorname{diag}(I_{xx}, I_{yy}, I_{zz})$, torques $\boldsymbol{\tau}_b = \begin{bmatrix} \tau_\phi & \tau_\theta & \tau_\psi \end{bmatrix}^T$ e amortecimento rotacional $\mathbf{D}_r = \operatorname{diag}(d_p, d_q, d_r)$:

$$\mathbf{J}\dot{\boldsymbol{\omega}}_b + \boldsymbol{\omega}_b \times (\mathbf{J}\boldsymbol{\omega}_b) = \boldsymbol{\tau}_b - \mathbf{D}_r \boldsymbol{\omega}_b$$

Em componentes:

$$\begin{aligned}
\dot{p} &= \frac{1}{I_{xx}}\left[\tau_\phi + (I_{yy} - I_{zz})\,q\,r - d_p p\right] \\
\dot{q} &= \frac{1}{I_{yy}}\left[\tau_\theta + (I_{zz} - I_{xx})\,p\,r - d_q q\right] \\
\dot{r} &= \frac{1}{I_{zz}}\left[\tau_\psi + (I_{xx} - I_{yy})\,p\,q - d_r r\right]
\end{aligned}$$

---

## 5. Modelo dos Motores e Alocação (Mixer)

Para cada rotor $i \in \{1, 2, 3, 4\}$ com velocidade angular $\Omega_i$:

$$f_i = k_f \Omega_i^2, \qquad M_i = k_m \Omega_i^2$$

Na configuração **quadricóptero em X** (braço de momento $l$, $s = \sin(\pi/4)$, $c = \cos(\pi/4)$):

$$\begin{bmatrix} T \\ \tau_\phi \\ \tau_\theta \\ \tau_\psi \end{bmatrix}
=
\begin{bmatrix}
k_f & k_f & k_f & k_f \\
-l k_f s & -l k_f s & l k_f s & l k_f s \\
l k_f c & -l k_f c & -l k_f c & l k_f c \\
-k_m & k_m & -k_m & k_m
\end{bmatrix}
\begin{bmatrix} \Omega_1^2 \\ \Omega_2^2 \\ \Omega_3^2 \\ \Omega_4^2 \end{bmatrix}$$

> Ajuste os sinais da matriz de acordo com a numeração real dos motores e o sentido de giro das hélices.

---

## 6. Linearização por Eixo (Hover)

Em torno do ponto de equilíbrio ($\phi \approx 0$, $\theta \approx 0$, $\boldsymbol{\omega}_b \approx \mathbf{0}$, $T \approx mg$):

* **Roll:** $\ddot{\phi} \approx \frac{\tau_\phi}{I_{xx}}$
* **Pitch:** $\ddot{\theta} \approx \frac{\tau_\theta}{I_{yy}}$
* **Yaw:** $\ddot{\psi} \approx \frac{\tau_\psi}{I_{zz}}$
* **Altitude:** $\ddot{z} \approx \frac{T}{m} - g$

---

## 7. Roteiro de Uso Antes e Depois do Frame

1. **Estimativa inicial de parâmetros (sem frame completo):**
   * $m$: soma de bateria, motores, ESCs, eletrônica e estimativa do frame.
   * $I_{xx}, I_{yy} \approx \frac{1}{2} m_{\text{braços}} l^2$ e $I_{zz} \approx I_{xx} + I_{yy}$.
2. **Validação em simulação (SIL / Python / Simulink):**
   * Injetar ruído e *bias* do MPU-6050 (e distorções do magnetômetro).
   * Validar o observador de atitude e as transições de failsafe do RTOS.
3. **Identificação experimental (com frame pronto):**
   * Aplicar degraus/varreduras isoladas em `roll`, `pitch`, `yaw` e empuxo coletivo.
   * Atualizar $m$, $l$, $k_f$, $k_m$ e $\mathbf{J}$ a partir dos dados registrados.

### principais gargalos
# Modelo Matemático do Drone em Quatérnions (Quadricóptero em X)

> Formulação Newton-Euler utilizando quatérnions unitários $\mathbf{q} = [w, x, y, z]^T$ ($\|\mathbf{q}\| = 1$) para simulação (SIL), projeto de observador de estados (AHRS / EKF) e integração direta com o controlador de atitude estilo PX4 (`AttCtrl`).

---

## 1. Vetores de Estado e Convenção

* **Posição (mundo):** $\mathbf{p} = \begin{bmatrix} x & y & z \end{bmatrix}^T$
* **Velocidade linear (mundo):** $\mathbf{v} = \begin{bmatrix} \dot{x} & \dot{y} & \dot{z} \end{bmatrix}^T$
* **Atitude (quatérnio corpo $\rightarrow$ mundo):** $\mathbf{q} = \begin{bmatrix} w & x & y & z \end{bmatrix}^T$
* **Velocidade angular no corpo (IMU):** $\boldsymbol{\omega}_b = \begin{bmatrix} p & q & r \end{bmatrix}^T$

---

## 2. Cinemática em Quatérnions

### Produto de Hamilton e conjugado
Para $\mathbf{q} = [w, \mathbf{v}]^T$, o inverso unitário é $\mathbf{q}^{-1} = \mathbf{q}^* = [w, -\mathbf{v}]^T$, e a multiplicação $\otimes$ segue a regra de Hamilton (`qmul`).

### Derivada temporal da atitude
$$\dot{\mathbf{q}} = \frac{1}{2}\,\mathbf{q} \otimes \begin{bmatrix} 0 \\ \boldsymbol{\omega}_b \end{bmatrix}$$

* **Vantagem no RTOS / `AttCtrl`:** elimina o *gimbal lock* e a matriz $\mathbf{W}(\phi,\theta)$ com $\tan\theta$ e $1/\cos\theta$.
* **Restrição numérica:** após integrar (ex.: Euler explícito ou `qaxang`), renormalize $\mathbf{q} \leftarrow \mathbf{q}/\|\mathbf{q}\|$ e aplique canonização de sinal para manter consistência de hemisfério.

### Matriz de rotação corpo $\rightarrow$ mundo ($\mathbf{R}(\mathbf{q})$)
$$\mathbf{R}(\mathbf{q}) =
\begin{bmatrix}
1 - 2(y^2 + z^2) & 2(xy - wz) & 2(xz + wy) \\
2(xy + wz) & 1 - 2(x^2 + z^2) & 2(yz - wx) \\
2(xz - wy) & 2(yz + wx) & 1 - 2(x^2 + y^2)
\end{bmatrix}$$

A terceira coluna de $\mathbf{R}(\mathbf{q})$ é o eixo $z$ do corpo no mundo (`qzaxis(q)`):

$$\mathbf{e}_z = \mathbf{R}(\mathbf{q})\begin{bmatrix}0\\0\\1\end{bmatrix} = \begin{bmatrix}2(xz + wy) \\ 2(yz - wx) \\ 1 - 2(x^2 + y^2)\end{bmatrix}$$

---

## 3. Dinâmica Translacional

Com massa $m$, gravidade $g$, empuxo total $T = \sum_{i=1}^{4} f_i$ (eixo $z$ positivo para cima no mundo) e matriz de arrasto linear $\mathbf{D}_t = \operatorname{diag}(d_x, d_y, d_z)$:

$$m\ddot{\mathbf{p}} =
\begin{bmatrix} 0 \\ 0 \\ -mg \end{bmatrix}
+ \mathbf{R}(\mathbf{q})\begin{bmatrix} 0 \\ 0 \\ T \end{bmatrix}
- \mathbf{D}_t \dot{\mathbf{p}}$$

---

## 4. Dinâmica Rotacional (Acoplada ao Quatérnio)

A equação de Euler continua no referencial do corpo (onde o giroscópio mede $\boldsymbol{\omega}_b$):

$$\mathbf{J}\dot{\boldsymbol{\omega}}_b + \boldsymbol{\omega}_b \times (\mathbf{J}\boldsymbol{\omega}_b) = \boldsymbol{\tau}_b - \mathbf{D}_r \boldsymbol{\omega}_b$$

Em componentes (com $\mathbf{J} = \operatorname{diag}(I_{xx}, I_{yy}, I_{zz})$ e amortecimento $\mathbf{D}_r = \operatorname{diag}(d_p, d_q, d_r)$):

$$\begin{aligned}
\dot{p} &= \frac{1}{I_{xx}}\left[\tau_\phi + (I_{yy} - I_{zz})\,q\,r - d_p p\right] \\
\dot{q} &= \frac{1}{I_{yy}}\left[\tau_\theta + (I_{zz} - I_{xx})\,p\,r - d_q q\right] \\
\dot{r} &= \frac{1}{I_{zz}}\left[\tau_\psi + (I_{xx} - I_{yy})\,p\,q - d_r r\right]
\end{aligned}$$

---

## 5. Alocação de Motores (Mixer em X)

Para cada rotor $i \in \{1, 2, 3, 4\}$ com velocidade angular $\Omega_i$, empuxo $f_i = k_f \Omega_i^2$ e momento de reação $M_i = k_m \Omega_i^2$ (braço $l$, $s = \sin(\pi/4)$, $c = \cos(\pi/4)$):

$$\begin{bmatrix} T \\ \tau_\phi \\ \tau_\theta \\ \tau_\psi \end{bmatrix}
=
\begin{bmatrix}
k_f & k_f & k_f & k_f \\
-l k_f s & -l k_f s & l k_f s & l k_f s \\
l k_f c & -l k_f c & -l k_f c & l k_f c \\
-k_m & k_m & -k_m & k_m
\end{bmatrix}
\begin{bmatrix} \Omega_1^2 \\ \Omega_2^2 \\ \Omega_3^2 \\ \Omega_4^2 \end{bmatrix}$$

> Ajuste os sinais da matriz de acordo com a numeração real dos motores e o sentido de giro das hélices.

---

## 6. Conexão Direta com o `AttCtrl`

O erro de atitude no corpo é dado por:

$$\mathbf{q}_e = \mathbf{q}^{-1} \otimes \mathbf{q}_d, \qquad \mathbf{e}_q = 2\,\operatorname{sign}(w_e)\begin{bmatrix}x_e \\ y_e \\ z_e\end{bmatrix}$$

O laço completo em cascata fica organizado em:

1. **Observador (9-DOF / AHRS):** entrega $\mathbf{q}$ e $\boldsymbol{\omega}_b$ compensado de *bias*.
2. **`AttCtrl` (atitude):** entrega $\boldsymbol{\omega}_{\text{cmd}}$ a partir de $\mathbf{q}_d$ e $\mathbf{q}$.
3. **Malha de taxa (*rate loop*):** compara $\boldsymbol{\omega}_{\text{cmd}} - \boldsymbol{\omega}_b$ para produzir os torques $\boldsymbol{\tau}_b$.
4. **Mixer + Failsafe:** converte $(T, \boldsymbol{\tau}_b)$ em $\Omega_i$ (ou zera as saídas em `SENSOR_FAULT` / `LANDED_SAFE`).

#### bateria
cada drone deverá ter uma bateria para funcionamento , oq dificultrá o trabalho

#### comunicação
A rede wifi exige um nivel especifico de tensão e corrente , para se manter ativo
, o que conecta os dois principais gargalos do projeto.


