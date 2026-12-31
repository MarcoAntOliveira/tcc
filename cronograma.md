## Semana 1 — Base, Escopo e Modelagem
Definir o escopo do projeto e mapear o fluxo em uma máquina de estados (macro e micro) antes de travar as equações.
- [x] Definir requisitos, escopo inicial e máquina de estados (modos e transições)
- [x] Consolidar modelo matemático base (`modelo.py`)
- [x] Validar equações com casos de teste e invariantes (ex.: norma de quatérnion)
- [x] Concluir implementação do escalonamento *Rate Monotonic* (RMS)
- [ ] Estudar e definir a formulação do observador de estados
- [ ] Mapear interfaces de comunicação (tópicos/serviços, taxas, transporte e políticas de QoS)
- [ ] Definir arquitetura do *heartbeat* em duas camadas (payload mínimo, taxa de 5–10 Hz, QoS `BEST_EFFORT`, regra de `timeout` e *failover*/`RTL`)
- [ ] I2c implementação no rms
## Semana 2 — Controle, Observador, FSM e Comunicação Básica
Fechar a malha inicial, integrar o observador, subir a FSM no RTOS e garantir a comunicação funcional com *heartbeat*.
- [ ] Ajustar ganhos em `altitude_control.py` (e checar acoplamento com `nav_quad.py`)
- [ ] Implementar o observador de estados
- [ ] Subir e validar ponte de comunicação com micro-ROS (agente, descoberta, *topics*/*services* básicos)
- [ ] Implementar a máquina de estados no FreeRTOS + micro-ROS (fila/notificação de eventos, guardas de transição, publicação do estado atual e *watchdog* local)
- [ ] Implementar *heartbeat* no FreeRTOS + micro-ROS (task TX com `vTaskDelayUntil`, monitor de RX/timeout, histerese contra *flap* e disparo de eventos para a FSM)
- [ ] Rodar simulação básica com ruído de sensor

## Semana 3 — Escalonamento Alternativo e Estresse do micro-ROS
Medir os limites reais de tempo real e de rede antes de tirar conclusão sobre o controlador.
- [ ] Implementar método alternativo de escalonamento (ex.: EDF ou *deadline monotonic*) e comparar *jitter*/preempção
- [ ] Estressar o micro-ROS ao máximo (alta frequência, *payload* maior, perda de pacote/reconexão, saturação de banda e impacto no *jitter* das *tasks*)
- [ ] Medir latência p95/p99 do *heartbeat* com múltiplos nós no mesmo AP para calibrar o `timeout_ticks`
- [ ] Rodar cenários de falha (degradação/queda de enlace e perda do mestre) e validar transições/recuperação da FSM no micro-ROS

## Semana 4 — Estratégias Alternativas de Controle e Fechamento
Comparar arquiteturas de controle sobre a mesma base de simulação, consolidar evidências e fechar o pacote.
- [ ] Testar outras possibilidades de controle (ex.: LQR, PID cascata, SMC ou controle não linear)
- [ ] Avaliar estabilidade, esforço de controle e sensibilidade ao atraso/escalonamento/comunicação
- [ ] Consolidar tabela comparativa (controle, escalonamento e gargalos de rede)
- [ ] Revisar *scripts*/reprodutibilidade e atualizar conclusões e limitações no `README.md`