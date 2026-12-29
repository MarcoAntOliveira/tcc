## Requisitos Funcionais
- [ ] **RF1 — Autonomia:** O enxame deve se manter em voo por no mínimo 20 min em condição nominal de teste (trajetória/pairado, com bateria e configuração embarcadas definidas).
- [ ] **RF2 — Comunicação com o mestre:** Os drones seguidores devem enviar estados/telemetria e *heartbeat* ao drone mestre via enlace sem fio.
- [ ] **RF3 — Contingência via base de solo:** Em caso de perda de comunicação com o mestre (detectada por *timeout* de *heartbeat*), os drones seguidores devem aceitar comandos de contingência/aborto diretamente da estação de solo.
- [ ] **RF4 — Controle global (MPC):** O sistema deve executar um controlador MPC centralizado no mestre, monitorando os estados do enxame para gerar referências de coordenação/formação.

## Requisitos Não Funcionais
- [ ] **RNF1 — Controle local independente:** Os drones seguidores devem manter malha local de estabilização e seguimento de referência capaz de operar mesmo sob atraso ou perda transitória de comandos do mestre.
- [ ] **RNF2 — Determinismo e tempo real (RTOS):** As tarefas críticas de controle local e monitoramento de *heartbeat* devem cumprir seus *deadlines* no FreeRTOS sem bloqueio por latência de rede ou serialização do micro-ROS.
- [ ] **RNF3 — Latência e resiliência de enlace:** A comunicação WLAN/micro-ROS deve tolerar perda eventual de pacotes utilizando QoS adequado e histerese de *timeout* antes de acionar a contingência do RF3.
- [ ] **RNF4 — Segurança operacional:** O sistema deve respeitar distância mínima de separação entre os drones e limites de área de teste (*geofence*).