# endowrist

Este repositório reúne ferramentas para modelagem, simulação e análise dos movimentos do instrumento cirúrgico **EndoWrist 420006 (Large Needle Driver)**, utilizando o MuJoCo como ambiente de simulação. São implementados dois métodos de modelagem e controle: cinemático e dinâmico.

## 1. Modelo do instrumento

O modelo do EndoWrist utilizado neste projeto foi **baseado no repositório [jhu-dvrk/dvrk_model](https://github.com/jhu-dvrk/dvrk_model/tree/main)**, desenvolvido no contexto do *da Vinci Research Kit (dVRK)*.

A descrição original do instrumento foi adaptada para permitir sua utilização independente do braço PSM e sua execução no MuJoCo.

As adaptações incluem:
- Isolamento do instrumento Large Needle Driver 420006 da estrutura completa do PSM;
- Ajustes na descrição URDF/MJCF para compatibilidade com o MuJoCo;
- Adequação de geometrias auxiliares e referências às malhas;
- Configuração de parâmetros físicos necessários à compilação do modelo.

O instrumento é representado por suas articulações de Roll, Wrist Pitch, Wrist Yaw e Jaw, incluindo o mecanismo articulado das duas mandíbulas.

## 2. Ambiente e execução

### 2.1. Instalação do MuJoCo

Crie um ambiente virtual Python e instale a interface do MuJoCo:

```bash
python3 -m venv env
source env/bin/activate

python -m pip install --upgrade pip
python -m pip install mujoco numpy
```

### 2.2. Visualização do instrumento

Entre no diretório que contém o modelo `mjmodel.xml` e os scripts de controle. Ative o ambiente virtual:

```bash
source env/bin/activate
```

Para abrir diretamente o visualizador do MuJoCo:

```bash
python -m mujoco.viewer --mjcf=mjmodel.xml
```

Os scripts de controle também inicializam automaticamente o modelo e seu respectivo visualizador, permitindo acompanhar a configuração do instrumento durante a execução dos cálculos.

### 2.3. Execução dos controladores

Cada controlador pode ser executado diretamente pelo Python:

```bash
python xxxx_control.py
```

## 3. Controle Cinemático

O controle cinemático (kine_control) modela o EndoWrist como uma cadeia cinemática serial e determina a posição cartesiana da extremidade da pinça a partir dos ângulos articulares, utilizando transformações homogêneas sucessivas ou parâmetros de Denavit-Hartenberg (DH). Os resultados são validados por meio da comparação com a posição de uma esfera posicionada na extremidade da pinça e monitorada diretamente no MuJoCo.

## 4. Controle Dinâmico

O controle dinâmico (dyna_control) calcula os torques articulares a partir das posições, velocidades e acelerações das juntas, considerando também as forças externas obtidas no MuJoCo. A modelagem é baseada nas equações de Lagrange e considera as propriedades inerciais do mecanismo e sua interação com o ambiente simulado.
