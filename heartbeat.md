# Arquitetura de Heartbeat (FreeRTOS + micro-ROS em WLAN)

Em **FreeRTOS + micro-ROS sobre WLAN (UDP/Wi-Fi)**, o *heartbeat* do enxame **não deve depender só do `rclc_executor` / DDS**. Em rede Wi-Fi, o agente XRCE-DDS pode engasgar, perder sessão ou atrasar por *retransmission* sem derrubar o rádio (ou vice-versa). A abordagem mais robusta é separar em **duas camadas**:

## 1. Camada de aplicação (micro-ROS / tópico leve)
Ideal para saber **quem está vivo e saudável no enxame** (bateria, modo da FSM, papel mestre/seguidor, *seq*):
- Publicar um tópico dedicado e enxuto (ex.: `/swarm/heartbeat` ou `/drone_X/hb`) em **5–10 Hz** (não precisa de 100 Hz).
- **QoS:** `BEST_EFFORT` (evita fila infinita/bloqueio em Wi-Fi ruim) e histórico curto (`depth = 1` ou `5`).
- **Conteúdo mínimo:** `drone_id`, `role` (mestre/seguidor/backup), `seq`, `fsm_state`, `battery_pct`, `uptime_ms`.

## 2. Camada de transporte / RTOS (FreeRTOS + Wi-Fi)
Ideal para detectar **morte de processo, *deadlock* ou queda real de rede** antes do ROS perceber:
- **Task dedicada de TX (FreeRTOS):** roda em prioridade média-alta (acima de telemetria pesada, abaixo de malha de controle crítica se ambos estiverem no mesmo MCU) com `vTaskDelayUntil` para evitar *drift*.
- **Task/Timer de RX + Monitoramento (timeout):** guarda `last_seen_tick[id]`. Se `now - last_seen > T_timeout` (ex.: 3–5× o período, com histerese), marca o nó como `SUSPECT` → `LOST`.
- **Sinal de vida local (watchdog):** só renova/publica o *heartbeat* se a *task* de controle/IMU atualizou um contador local (evita mandar *hb* de um nó com *loop* travado).

## Cuidados críticos em WLAN + micro-ROS
- **Não usar `rmw_uros_ping_agent()` dentro do *loop* de controle:** ele bloqueia/consome tempo e, em enxame mestre-seguidores, o que importa para eleição/contingência é o **pulso entre nós**, não só o *ping* até o agente.
- **Evitar tempestade de *broadcast*/multicast:** se todos os seguidores publicam *hb* ao mesmo tempo, o AP/Wi-Fi sofre com contenção; usar cadência leve e, se possível, um pequeno *jitter* ou IDs ordenados.
- **Histerese contra *flap* de rede:** em montanha/WLAN, 1 pacote perdido não é morte do mestre. Exigir *N* janelas vencidas (ex.: 300–500 ms sem *hb*) para disparar `FAILOVER` ou `RTL`.
- **Separação de domínio:** se houver *failover* de mestre, o *heartbeat* sozinho não resolve **split-brain** (dois mestres); ele precisa vir junto com `epoch` / `term` (contador monotônico de liderança) ou regra de *backup* estático.

## Próximo passo de validação
No teste de estresse do micro-ROS, medir a **latência p95/p99 do `hb`** com 1, 3 e 5 nós no mesmo AP antes de definir o `timeout_ticks` final.