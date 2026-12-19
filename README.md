# tcc
Este projeto é baseado em um controle de enxame de drone em duas camadas. na primeira camada de hardware usamos px4-autopilot
a qual possui todas as funcionalidades para o funcionamento individual de cada drone.Na camad de middleware usamos 
o ros2 para comunicação individual.A dinamica adotada para o enxame , é a mestre escravo que torna o drone mestre mais 
poderoso em questão de hardware.A ideia é que só o drone mestre use Ros2 e os escravos usem microros, com um controle 
mais autoral.


### principais gargalos

#### bateria
cada drone deverá ter uma bateria para funcionamento , oq dificultrá o trabalho

#### comunicação
A rede wifi exige um nivel especifico de tensão e corrente , para se manter ativo
, o que conecta os dois principais gargalos do projeto.
