# -*- coding: utf-8 -*-
"""
Robot Wheel Mold - Add-in para Autodesk Fusion

Gera uma roda para robô de combate em duas partes:
  - JANTE (impressa em 3D): aro, disco central com furos de alívio, cubo,
    furo do eixo (redondo / hexagonal / D), furos de fixação opcionais e
    fixação do silicone:
      * rasgos em "fechadura" no aro (o silicone entra e não deixa o pneu rodar)
      * abas laterais rebaixadas + furos cilíndricos (o silicone faz "rebites"
        de um lado ao outro da jante)
      * dentes axiais e canal central (opcionais)
  - PNEU (silicone vazado): corpo de referência, com o volume calculado.
  - MOLDE (impresso em 3D) para vazar o pneu à volta da jante:
      * Base   - placa + ressalto de centragem + pino central (entra no furo da jante)
      * Anel   - parede exterior (inteiro ou em 2 metades), com ranhuras de piso opcionais
      * Tampa  - fecha a cavidade, com furos de vazamento (com funil) e respiros
    Base, anel e tampa são apertados com parafusos que atravessam as três peças.

Eixo da roda = Z. A jante vai de z = 0 a z = largura.
"""

import adsk.core
import adsk.fusion
import traceback
import math
import json
import os
import re

APP_NAME = 'Roda + Molde (Robô)'
CMD_ID = 'RobotWheelMold_cmd'
CMD_NAME = 'Roda + Molde (Robô)'
CMD_TOOLTIP = ('Jante paramétrica para impressão 3D + molde para vazar o pneu em silicone '
               '(robô de combate).')
PANEL_ID = 'SolidCreatePanel'

HERE = os.path.dirname(os.path.abspath(__file__))
SETTINGS_FILE = os.path.join(HERE, 'last_settings.json')
RES_DIR = os.path.join(HERE, 'resources')

BORE_TYPES = ['Redondo', 'Hexagonal', 'D (com plano)']
POUR_SIZES = ['Manual (mm)', 'M3', 'M4', 'M5', 'M6']      # M3 = furo de Ø3 mm, …
VENT_SIZES = ['Manual (mm)', 'M2', 'M2.5', 'M3']
# Parafusos métricos (mm): furo passante médio ISO 273, passo, porca DIN 934 (entre faces, altura),
# anilha DIN 125 (Ø exterior, espessura), cabeça DIN 912 (Ø, altura = d, sextavado interior 'sock')
BOLTS = {
    'M2.5': dict(d=2.5, hole=2.9, pitch=0.45, nutS=5.0, nutH=2.0, washD=5.0, washT=0.5, headD=4.5, sock=2.0),
    'M3': dict(d=3.0, hole=3.4, pitch=0.5, nutS=5.5, nutH=2.4, washD=7.0, washT=0.5, headD=5.5, sock=2.5),
    'M4': dict(d=4.0, hole=4.5, pitch=0.7, nutS=7.0, nutH=3.2, washD=9.0, washT=0.8, headD=7.0, sock=3.0),
    'M5': dict(d=5.0, hole=5.5, pitch=0.8, nutS=8.0, nutH=4.0, washD=10.0, washT=1.0, headD=8.5, sock=4.0),
    'M6': dict(d=6.0, hole=6.6, pitch=1.0, nutS=10.0, nutH=5.0, washD=12.0, washT=1.6, headD=10.0, sock=5.0),
}
RIM_STYLES = ['Disco com furos de alívio', 'Disco cheio', 'Raios retos', 'Raios inclinados',
              'Flange para motor']
SPOKE_STYLES = ('Raios retos', 'Raios inclinados')
# parafuso de aperto: Ø de broca para abrir rosca (mm)
SET_SCREWS = {'M2': 1.6, 'M2.5': 2.05, 'M3': 2.5, 'M4': 3.3}
PRINT_MATERIALS = ['PLA', 'PETG', 'ABS', 'Nylon (PA)', 'TPU']
METAL_MATERIALS = ['Alumínio 6061', 'Alumínio 7075', 'Aço', 'Aço inox', 'Titânio']
RIM_MATERIALS = METAL_MATERIALS + PRINT_MATERIALS
BOLT_LENGTHS = [6, 8, 10, 12, 16, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 80, 90, 100, 110, 120]
PROFILES = ['Plano', 'Arredondado (mota)']
TREADS = ['Liso', 'Ranhuras axiais', 'Diagonais', 'Em V (chevron)', 'Circunferenciais', 'Blocos']
# valores carregados ao escolher um padrão de piso
TREAD_PRESETS = {
    'Liso': {},
    'Ranhuras axiais': dict(treadN=16, treadW=2.5, treadDp=1.5),
    'Diagonais': dict(treadN=14, treadW=2.5, treadDp=1.5, treadAngle=30),
    'Em V (chevron)': dict(treadN=12, treadW=2.5, treadDp=1.8, treadAngle=35),
    'Circunferenciais': dict(treadCircN=2, treadW=2.0, treadDp=1.2),
    'Blocos': dict(treadN=14, treadCircN=1, treadW=2.5, treadDp=1.8),
}
TREAD_AROUND = ('Ranhuras axiais', 'Diagonais', 'Em V (chevron)', 'Blocos')   # usam treadN
TREAD_CIRC = ('Circunferenciais', 'Blocos')                                     # usam treadCircN
TREAD_ANGLED = ('Diagonais', 'Em V (chevron)')                                  # usam treadAngle
PROFILE_SEGMENTS = 24       # troços cónicos que aproximam o arco do perfil de mota
PROFILE_SEGMENTS_PREVIEW = 10
SILICONE_DENSITY = 1.10     # g/cm3 (silicones de platina/estanho típicos: 1.05 - 1.25)
EPS = 0.002                 # cm - sobreposição para booleanas


# ---------------------------------------------------------------------------
# Definição dos parâmetros (valores em mm)
# kind: len (mm) | int | bool | list
# ---------------------------------------------------------------------------
def _L(i, label, v, tip=''):
    return dict(id=i, label=label, kind='len', default=float(v), tip=tip)


def _I(i, label, v, lo=0, hi=200, tip=''):
    return dict(id=i, label=label, kind='int', default=int(v), lo=lo, hi=hi, tip=tip)


def _B(i, label, v, tip=''):
    return dict(id=i, label=label, kind='bool', default=bool(v), tip=tip)


def _S(i, label, options, v, tip=''):
    return dict(id=i, label=label, kind='list', default=v, options=options, tip=tip)


# Separadores -> grupos -> parâmetros
TABS = [
    ('t_wheel', 'Roda', [
        ('Dimensões principais', True, [
            _L('tireD', 'Ø exterior do pneu', 64, 'Diâmetro final da roda (silicone).'),
            _L('width', 'Largura da roda', 18, 'Largura da jante = largura do pneu.'),
            _L('rimD', 'Ø exterior da jante', 48,
               'Espessura do silicone = (pneu - jante) / 2. Para robôs, 6-10 mm é um bom ponto de partida.'),
        ]),
        ('Perfil do pneu', True, [
            _S('profile', 'Perfil do piso', PROFILES, PROFILES[0],
               'Plano: cilindro. Arredondado (estilo mota): o Ø máximo fica no meio e '
               'diminui em arco até às bordas.'),
            _L('crownDrop', 'Redução do raio nas bordas', 3.0,
               'Quanto o raio do pneu é menor nas bordas do que no meio (perfil em arco).'),
            _L('edgeChamfer', 'Chanfro nas bordas do pneu', 0.8,
               'Chanfro a 45° nas duas arestas exteriores do pneu (0.5-1 mm). Evita que o silicone '
               'rasgue ao desmoldar e que a borda comece a desfazer-se nas curvas. 0 = aresta viva.'),
        ]),
        ('Piso do pneu', True, [
            _S('treadType', 'Padrão do piso', TREADS, TREADS[0],
               'Ao escolher um padrão são carregados valores típicos; depois podes afinar.'),
            _I('treadN', 'N.º de ranhuras à volta', 16, 1, 120),
            _I('treadCircN', 'N.º de ranhuras circunferenciais', 2, 1, 10),
            _I('treadAngle', 'Ângulo das ranhuras (graus)', 30, 5, 70,
               'Inclinação em relação ao eixo da roda (diagonais e em V).'),
            _L('treadW', 'Largura das ranhuras', 3),
            _L('treadDp', 'Profundidade das ranhuras', 1.5),
        ]),
    ]),
    ('t_rim', 'Jante', [
        ('Tipo de jante', True, [
            _S('rimStyle', 'Tipo de jante', RIM_STYLES, RIM_STYLES[0],
               'Disco com furos: o clássico, robusto e simples de imprimir.\n'
               'Disco cheio: o mais resistente a impactos laterais.\n'
               'Raios retos / inclinados: o mais leve; os inclinados absorvem melhor os choques.\n'
               'Flange para motor: sem cubo saliente, aparafusa diretamente à flange/campânula '
               'do motor (brushless outrunner ou cubo de aperto).'),
            _I('spokeN', 'N.º de raios', 5, 3, 12),
            _L('spokeW', 'Largura dos raios', 3.5),
            _I('spokeSweep', 'Inclinação dos raios (graus)', 25, 5, 60,
               'Quanto cada raio roda entre o cubo e o aro.'),
        ]),
        ('Aro e disco', True, [
            _L('rimT', 'Espessura do aro (radial)', 8,
               'Tem de ser maior que a profundidade dos rasgos e das abas laterais.'),
            _L('webT', 'Espessura do disco / raios', 4),
            _I('lightN', 'Furos de alívio', 5, 0, 24, '0 = disco cheio.'),
            _L('lightD', 'Ø dos furos de alívio', 7),
        ]),
        ('Cubo e eixo', True, [
            _L('hubD', 'Ø do cubo', 12),
            _L('hubW', 'Largura do cubo', 18,
               'Se for maior que a largura da roda, o cubo sai para fora dos dois lados '
               '(o molde ganha caixas para o acomodar).'),
            _S('boreType', 'Tipo de furo do eixo', BORE_TYPES, BORE_TYPES[2]),
            _L('boreS', 'Ø do eixo / entre faces', 4, 'Redondo e D: diâmetro. Hexagonal: distância entre faces.'),
            _L('flatD', 'Profundidade do plano (D)', 0.5),
            _L('boreClr', 'Folga no furo (raio)', 0.1, 'Ajuste para impressão 3D.'),
            _B('setScrew', 'Parafuso de aperto (grub screw)', False,
               'Furo radial no cubo que aperta no eixo (no plano do D). Fica na parte do cubo que sai '
               'para fora da roda, para a chave lá chegar: aumenta a largura do cubo.'),
            _S('setScrewSize', 'Medida do parafuso de aperto', list(SET_SCREWS.keys()), 'M3',
               'O furo tem o Ø de broca para abrir rosca (ou para um inserto roscado).'),
        ]),
        ('Furos de fixação no cubo', False, [
            _I('hubBoltN', 'N.º de furos', 0, 0, 12,
               'Para aparafusar a jante a um cubo/flange. 0 = sem furos. '
               'Obrigatório (3 ou mais) no tipo "Flange para motor".'),
            _L('hubBoltD', 'Ø dos furos', 3.2),
            _L('hubBoltC', 'Ø do círculo de furação', 14),
        ]),
    ]),
    ('t_anchor', 'Fixação do pneu', [
        ('Rasgos em fechadura (anti-rotação)', True, [
            _I('keyN', 'N.º de rasgos', 10, 0, 60,
               'Cortes do aro para dentro, com pescoço estreito e fundo redondo. '
               'O silicone enche-os e o pneu não consegue rodar nem soltar-se. 0 = sem rasgos.'),
            _L('keyNeck', 'Largura do pescoço', 2.0),
            _L('keyBulb', 'Ø do fundo redondo', 3.5),
            _L('keyDepth', 'Profundidade (até ao centro do fundo)', 4.0),
        ]),
        ('Furos radiais na parede do aro', True, [
            _I('radN', 'N.º de furos por fila', 10, 0, 60,
               'Furos cilíndricos que entram pela superfície exterior do aro, a meio caminho entre os rasgos. '
               'O silicone enche-os e prende o pneu. 0 = sem furos.'),
            _I('radRows', 'N.º de filas (ao longo da largura)', 2, 1, 6),
            _L('radD', 'Ø dos furos', 2.5),
            _L('radDp', 'Profundidade dos furos', 3.0, 'Quanto o furo entra no aro, a partir do Ø exterior da jante.'),
            _B('radStagger', 'Desencontrar as filas', False,
               'Roda as filas alternadas em sentidos opostos. Com rasgos, o desvio é calculado '
               'automaticamente para os furos não tocarem nos rasgos.'),
        ]),
        ('Abas laterais', False, [
            _L('sideT', 'Espessura das abas (por lado)', 0,
               'Rebaixo nas duas faces da jante, junto ao aro, que o silicone cobre. 0 = sem abas.'),
            _L('sideH', 'Altura das abas (radial)', 4.0),
        ]),
        ('Dentes e canal (opcional)', False, [
            _I('teethN', 'Dentes no aro', 0, 0, 120, 'Nervuras axiais salientes. 0 = sem dentes.'),
            _L('teethH', 'Altura dos dentes', 2),
            _L('teethW', 'Largura dos dentes', 3),
            _L('grooveD', 'Profundidade do canal central', 0, '0 = sem canal.'),
            _L('grooveW', 'Largura do canal central', 4),
        ]),
    ]),
    ('t_mold', 'Molde', [
        ('Paredes e encaixes', True, [
            _L('wall', 'Espessura da parede do anel', 10),
            _L('baseT', 'Espessura da base', 4),
            _L('lidT', 'Espessura da tampa', 4),
            _L('lipH', 'Altura do ressalto de centragem', 3,
               'A base e a tampa entram no anel por esta altura (alinham tudo com a jante).'),
            _L('clr', 'Folga de encaixe', 0.2, 'Folga radial entre peças impressas do molde.'),
            _B('split', 'Anel em 2 metades', True, 'Facilita a desmoldagem.'),
        ]),
        ('Parafusos de fecho', True, [
            _S('boltSize', 'Medida do parafuso', list(BOLTS.keys()), 'M3',
               'Parafuso de cabeça cilíndrica (DIN 912 / ISO 4762) com porca e anilhas. '
               'O furo passante é calculado sozinho.'),
            _B('boltAuto', 'N.º de parafusos automático', True,
               'Um parafuso a cada ~40 mm de perímetro, no mínimo 4 e sempre par '
               '(cada metade do anel fica com o mesmo número).'),
            _I('boltN', 'N.º de parafusos', 4, 0, 16, '0 = sem parafusos (prende com grampos ou elásticos).'),
            _B('nutTrap', 'Porca embutida na base', False,
               'Caixa hexagonal por baixo da base: a porca fica presa, só precisas de uma chave e o '
               'parafuso não sai por baixo. Precisa de uma base mais grossa (o resumo diz quanto).'),
        ]),
        ('Vazamento e respiros', True, [
            _I('pourN', 'N.º de furos de vazamento', 2, 1, 12),
            _S('pourSize', 'Medida do vazamento', POUR_SIZES, POUR_SIZES[0],
               'M3 = furo de Ø3 mm, M4 = Ø4 mm, … Útil para tapar o furo com um parafuso depois de vazar.'),
            _L('pourD', 'Ø do furo de vazamento', 5,
               'Tem de caber no silicone por baixo da tampa; se não couber, aparece um erro com o máximo.'),
            _I('ventN', 'N.º de respiros', 4, 0, 24),
            _S('ventSize', 'Medida dos respiros', VENT_SIZES, VENT_SIZES[0]),
            _L('ventD', 'Ø dos respiros', 1.5),
            _B('keyVents', 'Respiro por cima de cada rasgo', True,
               'Deixa sair o ar preso no fundo dos rasgos em fechadura.'),
        ]),
    ]),
    ('t_out', 'Gerar', [
        ('Opções', True, [
            _B('makeTire', 'Criar corpo do pneu (silicone)', True),
            _B('makeHardware', 'Criar parafusos, porcas e anilhas', True,
               'Modela a fixação do molde já montada (não entra na exportação STL).'),
            _B('makeHubTest', 'Criar peça de teste de encaixe do cubo', True,
               'Só o cubo da jante (furo do eixo e parafuso de aperto), ao lado da roda. Imprime-se em '
               'minutos para testar o encaixe no eixo do motor antes de fazer a jante. Entra na exportação STL.'),
            _B('explode', 'Vista explodida', False),
            _B('preview', 'Pré-visualizar ao alterar', True,
               'Mostra a roda e o molde enquanto mudas valores (versão leve, sem parafusos). '
               'Desliga se o computador ficar lento.'),
            _B('exportStl', 'Exportar STL no fim', False, 'Pede uma pasta e exporta a jante e as peças do molde.'),
        ]),
        ('Materiais', True, [
            _B('applyMaterials', 'Atribuir materiais às peças', True,
               'Jante e molde com o filamento escolhido, pneu em silicone e fixação em aço. '
               'Assim o Fusion calcula as massas.'),
            _S('rimMat', 'Material da jante', RIM_MATERIALS, 'Alumínio 6061',
               'Metal (alumínio, aço, titânio) para uma jante maquinada, ou filamento para uma jante '
               'impressa (PETG ou nylon aguentam melhor os impactos do que PLA).'),
            _S('moldMat', 'Material do molde', PRINT_MATERIALS, 'PLA'),
        ]),
    ]),
]

PARAMS = {d['id']: d for _, _, groups in TABS for _, _, items in groups for d in items}
DEFAULTS = {k: d['default'] for k, d in PARAMS.items()}

PRESET_CUSTOM = 'Personalizado'
PRESETS = {
    'Beetle 1.5 kg  -  Ø64 x 18 mm': dict(
        tireD=64, width=18, rimD=48, rimT=8, webT=4, lightN=5, lightD=7,
        hubD=12, hubW=18, boreType=BORE_TYPES[2], boreS=4, flatD=0.5,
        keyN=10, keyNeck=2.0, keyBulb=3.5, keyDepth=4.0,
        sideT=0, sideH=4.0, radN=10, radRows=2, radD=2.5, radDp=3.0, radStagger=False,
        wall=10, baseT=4, lidT=4, lipH=3, boltSize='M3', pourD=5, ventD=1.5),
    'Antweight 150 g  -  Ø35 x 10 mm': dict(
        tireD=35, width=10, rimD=25, rimT=5, webT=3, lightN=0, lightD=2,
        hubD=8, hubW=10, boreType=BORE_TYPES[2], boreS=3, flatD=0.5,
        keyN=8, keyNeck=1.4, keyBulb=2.2, keyDepth=2.4,
        sideT=0, sideH=2.6, radN=8, radRows=1, radD=1.6, radDp=2.0, radStagger=False,
        wall=8, baseT=3, lidT=3, lipH=2, boltSize='M3', pourD=3.5, ventD=1.2),
    'Hobby/Plant 1.36 kg  -  Ø76 x 25 mm': dict(
        tireD=76, width=25, rimD=56, rimT=9, webT=5, lightN=6, lightD=8,
        hubD=16, hubW=25, boreType=BORE_TYPES[0], boreS=8, flatD=0.5,
        keyN=12, keyNeck=2.5, keyBulb=4.5, keyDepth=5.0,
        sideT=0, sideH=5.0, radN=12, radRows=2, radD=3.0, radDp=4.0, radStagger=False,
        wall=12, baseT=5, lidT=5, lipH=3, boltSize='M4', pourD=6, ventD=1.5),
}

_app = None
_ui = None
_handlers = []
_inp = {}          # id -> CommandInput (preenchido ao criar o diálogo)
_info_ids = []     # caixas de resumo (uma por separador)
_busy = False      # evita reentrância ao escrever valores


# ---------------------------------------------------------------------------
# Utilitários
# ---------------------------------------------------------------------------
def load_settings():
    s = dict(DEFAULTS)
    try:
        if os.path.exists(SETTINGS_FILE):
            with open(SETTINGS_FILE, 'r', encoding='utf-8') as f:
                saved = json.load(f)
            for k, v in saved.items():
                if k not in s:
                    continue
                if isinstance(s[k], bool):
                    if isinstance(v, bool):
                        s[k] = v
                elif isinstance(s[k], int):
                    if isinstance(v, int) and not isinstance(v, bool):
                        s[k] = max(PARAMS[k]['lo'], min(PARAMS[k]['hi'], v))
                elif isinstance(s[k], float):
                    if isinstance(v, (int, float)) and not isinstance(v, bool):
                        s[k] = float(v)
                elif isinstance(s[k], str):
                    if v in PARAMS[k].get('options', []):
                        s[k] = v
    except Exception:
        pass
    return s


def save_settings(p):
    try:
        with open(SETTINGS_FILE, 'w', encoding='utf-8') as f:
            json.dump({k: p[k] for k in DEFAULTS if k in p}, f, indent=2, ensure_ascii=False)
    except Exception:
        pass


def mm(v):
    """mm -> cm (unidade interna da API)."""
    return v / 10.0


def P(x, y, z):
    return adsk.core.Point3D.create(x, y, z)


def V(x, y, z):
    return adsk.core.Vector3D.create(x, y, z)


def bore_circ_r(p):
    """Raio circunscrito do furo do eixo (mm), sem folga."""
    s = p['boreS']
    if p['boreType'] == BORE_TYPES[1]:
        return s / 2.0 / math.cos(math.radians(30))
    return s / 2.0


def derived(p):
    """Grandezas derivadas (mm)."""
    d = {}
    d['Rt'] = p['tireD'] / 2.0
    d['Rr'] = p['rimD'] / 2.0
    d['gap'] = d['Rt'] - d['Rr']
    d['hubR'] = p['hubD'] / 2.0
    d['style'] = p['rimStyle']
    d['flange'] = p['rimStyle'] == 'Flange para motor'
    d['spokes'] = p['rimStyle'] in SPOKE_STYLES
    d['lights'] = p['rimStyle'] == RIM_STYLES[0] and p['lightN'] > 0
    hubW = p['webT'] if d['flange'] else p['hubW']       # a flange não tem cubo saliente
    d['hz0'] = (p['width'] - hubW) / 2.0
    d['hz1'] = (p['width'] + hubW) / 2.0
    d['prot'] = max(0.0, -d['hz0'])                   # quanto o cubo sai para cada lado
    d['teethH'] = p['teethH'] if p['teethN'] > 0 else 0.0
    d['tread'] = p['treadType'] != TREADS[0] and p['treadDp'] > 0
    d['treadDp'] = p['treadDp'] if d['tread'] else 0.0
    d['moto'] = p['profile'] == PROFILES[1] and p['crownDrop'] > 0
    d['Re'] = d['Rt'] - p['crownDrop'] if d['moto'] else d['Rt']   # raio do pneu nas bordas
    # silicone "livre" na radial, no sítio mais fino (bordas, por cima dos dentes)
    d['free'] = d['Re'] - p['edgeChamfer'] - d['Rr'] - d['teethH'] - d['treadDp']
    d['Rm'] = d['Rt'] + p['wall']
    d['webIn'] = d['hubR']
    d['webOut'] = d['Rr'] - p['rimT']
    d['lightR'] = (d['webIn'] + d['webOut']) / 2.0
    # Furos da tampa: na face de cima do pneu, entre a jante (e os dentes) e o bordo já chanfrado.
    # As ranhuras do piso não contam: os furos ficam nos espaços entre elas (ver lid_holes).
    d['topR'] = d['Re'] - p['edgeChamfer']
    d['pourR'] = (d['Rr'] + d['teethH'] + d['topR']) / 2.0
    d['ribsAtTop'] = d['tread'] and p['treadType'] in TREAD_AROUND
    d['keyReach'] = (p['keyDepth'] + p['keyBulb'] / 2.0) if p['keyN'] > 0 else 0.0
    d['sideOn'] = p['sideT'] > 0
    d['sideH'] = p['sideH'] if d['sideOn'] else 0.0
    d['radDp'] = p['radDp'] if p['radN'] > 0 else 0.0
    # quanto o silicone entra na jante (para dentro do Ø da jante)
    d['reach'] = max(p['grooveD'], d['sideH'], d['keyReach'], d['radDp'])
    return d


def bolt_count(p, d):
    """N.º de parafusos do molde (automático: ~1 por cada 40 mm de perímetro, mín. 4, par)."""
    if not p['boltAuto']:
        return p['boltN']
    rb = (d['Rt'] + d['Rm']) / 2.0
    n = max(4, int(math.ceil(2 * math.pi * rb / 40.0)))
    return n + (n % 2)


def bolt_plan(p, d):
    """Parafusos de fecho do molde: medida, quantidade, comprimento mínimo e comercial (mm)."""
    b = BOLTS[p['boltSize']]
    n = bolt_count(p, d)
    grip = p['baseT'] + p['width'] + 2 * p['lipH'] + p['lidT']    # altura do molde fechado
    protr = max(1.5, 2 * b['pitch'])                              # rosca a sair da porca
    pocket = 0.0
    base_need = 0.0
    if p['nutTrap']:
        # A porca fica numa caixa hexagonal por baixo da base e o parafuso não pode sair da base.
        # Escolhe o maior comprimento comercial que cabe no molde (anilha + molde) e que ainda
        # atravessa a porca; a caixa fica com a profundidade necessária para isso.
        stack = b['washT'] + grip
        lmin = stack - (p['baseT'] - 1.2) + b['nutH'] + protr      # caixa máxima = base - 1.2 mm
        lmax = stack
        fits = [L for L in BOLT_LENGTHS if lmin - 1e-6 <= L <= lmax + 1e-6]
        length = fits[-1] if fits else next((L for L in reversed(BOLT_LENGTHS) if L <= lmax), None)
        if length is not None:
            pocket = (stack - length) + b['nutH'] + protr + 0.3       # do fundo da base ao topo da porca
            base_need = pocket + 1.2
    else:
        # anilha + molde + anilha + porca + rosca a sair
        lmin = 2 * b['washT'] + grip + b['nutH'] + protr
        lmax = lmin + 10.0
        length = next((L for L in BOLT_LENGTHS if L >= lmin - 1e-6), None)
    return dict(size=p['boltSize'], n=n, grip=grip, pocket=pocket, base_need=base_need,
                lmin=lmin, lmax=lmax, length=length, nuts=n,
                washers=n if p['nutTrap'] else 2 * n, **b)


def bolt_bom(bp):
    """Texto da lista de parafusos (ex.: '4 x M3 x 30 mm')."""
    if bp['n'] == 0:
        return 'sem parafusos'
    return ('%d &times; %s &times; %d mm (DIN 912) + %d porcas + %d anilhas'
            % (bp['n'], bp['size'], bp['length'] or 0, bp['nuts'], bp['washers']))


def _metric(size):
    """'M4' -> 4.0; 'Manual (mm)' -> None."""
    m = re.match(r'^M(\d+(?:\.\d+)?)$', size or '')
    return float(m.group(1)) if m else None


def pour_d(p, d):
    """Ø do furo de vazamento (mm): o escolhido à mão ou pela medida M. Nunca é limitado em silêncio:
    se não couber, check() dá erro com o máximo."""
    return _metric(p.get('pourSize')) or p['pourD']


def vent_d(p, d):
    return _metric(p.get('ventSize')) or p['ventD']


def hole_max(d):
    """Ø máximo de um furo da tampa: silicone na face de cima, da jante (e dentes) ao bordo do pneu,
    com 0.2 mm de margem de cada lado."""
    return d['topR'] - d['Rr'] - d['teethH'] - 0.4


def lid_holes(p, d):
    """Ângulos dos furos da tampa. Sem ranhuras na face de cima: repartidos à volta. Com ranhuras: cada furo
    a meio de um espaço entre duas ranhuras. Devolve dict pour, vent (rad), gap (mm, no raio dos furos), slots."""
    two = 2 * math.pi
    out = {'pour': [], 'vent': [], 'gap': float('inf'), 'slots': 10 ** 6}
    if not d['ribsAtTop']:
        out['pour'] = [two * i / p['pourN'] for i in range(p['pourN'])]
        out['vent'] = [two * (j + 0.5) / p['ventN'] for j in range(p['ventN'])]
        return out
    n, t, w = p['treadN'], math.radians(p['treadAngle']), p['width']
    rc = ((d['Re'] - d['treadDp'] - 0.3) + (d['Rt'] + 0.6)) / 2.0     # raio a que as nervuras são construídas
    top_off = 0.0                                                   # desvio (mm) da nervura na face de cima
    if p['treadType'] == 'Diagonais':
        top_off = (w / 2.0) * math.tan(t)
    elif p['treadType'] == 'Em V (chevron)':
        top_off = -(w / 2.0) * math.tan(t)
    rib_w = p['treadW'] / math.cos(t) if p['treadType'] in TREAD_ANGLED else p['treadW']
    out['gap'] = two * d['pourR'] / n - rib_w * (d['pourR'] / rc) - 0.2
    out['slots'] = n

    def gap_angle(k):
        return top_off / rc + two * (k + 0.5) / n
    used = []
    for i in range(p['pourN']):
        k = (i * n // p['pourN']) % n
        used.append(k)
        out['pour'].append(gap_angle(k))
    free_k = [k for k in range(n) if k not in used]
    for j in range(p['ventN']):
        k = free_k[int((j + 0.5) * len(free_k) / p['ventN']) % len(free_k)] if free_k else int((j + 0.5) * n / p['ventN']) % n
        out['vent'].append(gap_angle(k))
    return out


def profile_r(p, d, z):
    """Raio exterior do pneu (mm) à altura z (mm, 0..largura)."""
    if not d['moto']:
        return d['Rt']
    c = p['width'] / 2.0
    s = p['crownDrop']
    R = (c * c + s * s) / (2.0 * s)          # raio do arco do perfil
    dz = z - c
    return d['Rt'] - R + math.sqrt(max(0.0, R * R - dz * dz))


def approx_volume(p, d):
    """Volume aproximado de silicone (cm3), sem contar rasgos/furos."""
    n = 60
    v = 0.0
    for i in range(n):
        z = p['width'] * (i + 0.5) / n
        v += math.pi * (profile_r(p, d, z) ** 2 - d['Rr'] ** 2) * p['width'] / n
    return v / 1000.0


def key_angle(p, i):
    return 2.0 * math.pi * i / p['keyN']


def _rad_layout(p, delta):
    """(ângulo, z mm) dos furos radiais. As filas pares rodam -delta e as ímpares +delta."""
    out = []
    if p['radN'] <= 0:
        return out
    off = (math.pi / p['keyN']) if p['keyN'] > 0 else 0.0
    step = 2.0 * math.pi / p['radN']
    rows = max(1, p['radRows'])
    for k in range(rows):
        z = p['width'] * (k + 1) / (rows + 1.0)
        o = off + ((delta if k % 2 else -delta) if rows > 1 else 0.0)
        for i in range(p['radN']):
            out.append((step * i + o, z))
    return out


def stagger_delta(p):
    """Rotação de cada fila (rad) para desencontrar as filas.
    Sem rasgos: meio passo entre filas. Com rasgos: o maior desvio (até 1/4 do passo)
    que mantém os furos afastados dos rasgos; 0 se não houver espaço."""
    if not p['radStagger'] or p['radN'] <= 0 or p['radRows'] < 2:
        return 0.0
    step = 2.0 * math.pi / p['radN']
    if p['keyN'] == 0:
        return step / 4.0
    d = derived(p)
    for k in range(40, 0, -1):
        delta = step / 4.0 * k / 40.0
        if not _holes_clash_keys(p, d, _rad_layout(p, delta)):
            return delta
    return 0.0


def rad_holes(p):
    """Lista (ângulo, z em mm) dos furos radiais, já com o desencontro aplicado."""
    return _rad_layout(p, stagger_delta(p))


def _dist_point_seg(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / (vx * vx + vy * vy)))
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


def _dist_seg_seg(a0, a1, b0, b1):
    """Distância mínima entre dois segmentos 2D que não se cruzam."""
    return min(_dist_point_seg(a0[0], a0[1], b0[0], b0[1], b1[0], b1[1]),
               _dist_point_seg(a1[0], a1[1], b0[0], b0[1], b1[0], b1[1]),
               _dist_point_seg(b0[0], b0[1], a0[0], a0[1], a1[0], a1[1]),
               _dist_point_seg(b1[0], b1[1], a0[0], a0[1], a1[0], a1[1]))


def rad_clash_keys(p, d):
    """True se algum furo radial tocar num rasgo em fechadura (vista de cima, folga 0.6 mm)."""
    return _holes_clash_keys(p, d, rad_holes(p))


def _holes_clash_keys(p, d, holes):
    if p['keyN'] == 0 or p['radN'] == 0:
        return False
    hr = p['radD'] / 2.0
    rb = d['Rr'] - p['keyDepth']
    r0 = d['Rr'] - p['radDp']
    for ha, _z in holes:
        h0 = (r0 * math.cos(ha), r0 * math.sin(ha))
        h1 = (d['Rr'] * math.cos(ha), d['Rr'] * math.sin(ha))
        for k in range(p['keyN']):
            ka = key_angle(p, k)
            c, s = math.cos(ka), math.sin(ka)
            if _dist_point_seg(rb * c, rb * s, h0[0], h0[1], h1[0], h1[1]) < hr + p['keyBulb'] / 2.0 + 0.6:
                return True
            if _dist_seg_seg(h0, h1, (rb * c, rb * s), (d['Rr'] * c, d['Rr'] * s)) < hr + p['keyNeck'] / 2.0 + 0.6:
                return True
    return False


def check(p):
    """Devolve lista de erros (strings). Lista vazia = parâmetros válidos."""
    e = []
    d = derived(p)
    positive = ['tireD', 'width', 'rimD', 'rimT', 'webT', 'hubD', 'hubW', 'boreS',
                'wall', 'baseT', 'lidT', 'lipH', 'pourD']
    for k in positive:
        if p[k] <= 0:
            e.append('"%s" tem de ser maior que zero.' % PARAMS[k]['label'])
    if e:
        return e
    for k in ['clr', 'boreClr', 'grooveD', 'flatD', 'sideT']:
        if p[k] < 0:
            e.append('"%s" não pode ser negativo.' % PARAMS[k]['label'])

    if d['gap'] < 1.0:
        e.append('A jante tem de ter pelo menos 2 mm de diâmetro a menos que o pneu.')
    if p['profile'] == PROFILES[1]:
        if p['crownDrop'] <= 0:
            e.append('Perfil de mota: a redução do raio nas bordas tem de ser > 0.')
        elif p['crownDrop'] > p['width'] / 2.0:
            e.append('Perfil de mota: a redução nas bordas não pode passar de metade da largura (%.1f mm).'
                     % (p['width'] / 2.0))
        elif d['Re'] - d['Rr'] - d['teethH'] < 1.5:
            e.append('Perfil de mota: nas bordas ficam só %.1f mm de silicone por cima da jante. '
                     'Reduz a redução nas bordas ou o Ø da jante.' % (d['Re'] - d['Rr'] - d['teethH']))
        if not p['split']:
            e.append('Com perfil de mota o anel do molde tem de ser em 2 metades (separador Molde), '
                     'senão o pneu não sai.')

    # --- fixação do silicone
    if p['keyN'] > 0:
        if p['keyNeck'] <= 0 or p['keyBulb'] <= 0 or p['keyDepth'] <= 0:
            e.append('Rasgos: pescoço, Ø do fundo e profundidade têm de ser > 0 (ou põe 0 rasgos).')
        elif p['keyBulb'] < p['keyNeck'] + 0.4:
            e.append('Rasgos: o fundo redondo tem de ser mais largo que o pescoço (senão não prende).')
        if d['keyReach'] > p['rimT'] - 1.0:
            e.append('Rasgos demasiado fundos: com %.1f mm de aro, profundidade + Ø/2 tem de ser <= %.1f mm.'
                     % (p['rimT'], p['rimT'] - 1.0))
        rb = d['Rr'] - p['keyDepth']
        if 2 * math.pi * rb / p['keyN'] < p['keyBulb'] + 1.5:
            e.append('Demasiados rasgos para este diâmetro (ficam colados uns aos outros).')
    if d['sideOn']:
        if p['sideH'] <= 0:
            e.append('Abas laterais: a altura tem de ser > 0 (ou põe espessura 0).')
        if p['sideH'] > p['rimT'] - 1.0:
            e.append('Abas laterais demasiado altas: max. %.1f mm com este aro.' % (p['rimT'] - 1.0))
        if 2 * p['sideT'] > p['width'] - 2.0:
            e.append('Abas laterais demasiado espessas: tem de ficar >= 2 mm de jante no meio.')
    if p['radN'] > 0:
        rows = max(1, p['radRows'])
        if p['radD'] <= 0 or p['radDp'] <= 0:
            e.append('Furos radiais: Ø e profundidade têm de ser > 0 (ou põe 0 furos).')
        elif p['radDp'] > p['rimT'] - 1.0:
            e.append('Furos radiais demasiado fundos: max. %.1f mm com %.1f mm de aro.'
                     % (p['rimT'] - 1.0, p['rimT']))
        elif p['width'] / (rows + 1.0) < p['radD'] / 2.0 + 0.8:
            e.append('Furos radiais: demasiadas filas ou Ø grande demais para a largura da roda.')
        elif 2 * math.pi * (d['Rr'] - p['radDp']) / p['radN'] < p['radD'] + 1.0 and not p['radStagger']:
            e.append('Demasiados furos radiais por fila para este diâmetro.')
        elif rad_clash_keys(p, d):
            e.append('Os furos radiais tocam nos rasgos: muda o n.º de furos/rasgos, o Ø ou a profundidade '
                     '(ou desliga "Desencontrar as filas").')
    if p['teethN'] > 0:
        if p['teethH'] <= 0 or p['teethW'] <= 0:
            e.append('Dentes: altura e largura têm de ser > 0 (ou põe 0 dentes).')
        if d['teethH'] > d['gap'] - 1.0:
            e.append('Dentes demasiado altos: tem de ficar >= 1 mm de silicone por cima.')
        if p['teethN'] * p['teethW'] > 0.8 * math.pi * p['rimD']:
            e.append('Dentes demasiado largos/muitos para o perímetro do aro.')
    if p['grooveD'] > 0:
        if p['rimT'] < p['grooveD'] + 0.8:
            e.append('O aro tem de ter pelo menos mais 0.8 mm do que a profundidade do canal.')
        if p['grooveW'] <= 0 or p['grooveW'] > p['width'] - 2.0:
            e.append('Largura do canal inválida (tem de ser > 0 e deixar 1 mm de cada lado).')

    if p['edgeChamfer'] < 0:
        e.append('O chanfro das bordas não pode ser negativo.')
    elif p['edgeChamfer'] > min(p['width'] / 4.0, 3.0):
        e.append('Chanfro das bordas demasiado grande: max. %.1f mm.' % min(p['width'] / 4.0, 3.0))

    # --- piso
    tt = p['treadType']
    if tt != TREADS[0]:
        if p['treadW'] <= 0 or p['treadDp'] <= 0:
            e.append('Piso: largura e profundidade das ranhuras têm de ser > 0.')
        if d['free'] < 1.0:
            e.append('Piso: ranhuras demasiado profundas (fica menos de 1 mm de silicone por cima da jante).')
        if tt in TREAD_AROUND:
            w_eff = p['treadW'] / math.cos(math.radians(p['treadAngle'])) if tt in TREAD_ANGLED else p['treadW']
            if p['treadN'] * w_eff > 0.7 * math.pi * p['tireD']:
                e.append('Piso: demasiadas ranhuras (ou demasiado largas) para o perímetro do pneu.')
        if tt in TREAD_CIRC:
            if p['treadCircN'] * (p['treadW'] + 1.5) > p['width'] - 1.0:
                e.append('Piso: as ranhuras circunferenciais não cabem na largura da roda.')
        if tt != 'Ranhuras axiais' and not p['split']:
            e.append('Com este padrão de piso o anel do molde tem de ser em 2 metades (separador Molde), '
                     'senão o pneu não sai.')

    # --- jante
    if p['webT'] > p['width']:
        e.append('O disco central não pode ser mais largo que a roda.')
    if d['webOut'] - d['hubR'] < 0.5:
        e.append('O cubo é demasiado grande para o interior do aro (reduz o cubo ou a espessura do aro).')
    rb = bore_circ_r(p) + p['boreClr']
    if rb > d['hubR'] - 1.0:
        e.append('O furo do eixo deixa menos de 1 mm de parede no cubo.')
    if p['boreType'] == BORE_TYPES[2] and p['flatD'] >= p['boreS'] / 2.0:
        e.append('O plano do furo em D tem de ser menor que o raio do furo.')
    if d['prot'] > 0:
        if d['prot'] > p['lipH'] + p['baseT'] - 1.0 or d['prot'] > p['lipH'] + p['lidT'] - 1.0:
            e.append('O cubo sai %.1f mm para cada lado: aumenta a base/tampa do molde.' % d['prot'])
        if d['hubR'] + p['clr'] > d['Rr'] - p['rimT']:
            e.append('O cubo sai para fora da roda mas é quase do tamanho do aro.')
    if d['spokes']:
        if p['spokeW'] <= 0:
            e.append('Raios: a largura tem de ser > 0.')
        elif p['spokeN'] * (p['spokeW'] + 0.8) > 2 * math.pi * d['hubR']:
            e.append('Raios demasiado largos (ou demasiados) para caberem à volta do cubo: '
                     'aumenta o Ø do cubo ou reduz a largura/número de raios.')
        if p['spokeW'] > (d['webOut'] - d['hubR']):
            e.append('Raios mais largos do que compridos: reduz a largura dos raios.')
    if d['flange'] and p['hubBoltN'] < 3:
        e.append('O tipo "Flange para motor" precisa de pelo menos 3 furos de fixação '
                 '(separador Jante, grupo "Furos de fixação no cubo").')
    if p['setScrew']:
        sd = SET_SCREWS[p['setScrewSize']]
        need = sd + 2.0
        if d['flange']:
            e.append('A flange para motor não tem cubo saliente para o parafuso de aperto: desliga-o.')
        elif d['prot'] < need:
            e.append('O parafuso de aperto %s precisa que o cubo saia pelo menos %.1f mm de cada lado da '
                     'roda (largura do cubo >= %.1f mm) para a chave lá chegar.'
                     % (p['setScrewSize'], need, p['width'] + 2 * need))
        if d['hubR'] - (bore_circ_r(p) + p['boreClr']) < 2.0:
            e.append('O cubo é demasiado fino para o parafuso de aperto (precisa de 2 mm de parede).')
    if d['lights']:
        span = d['webOut'] - d['webIn']
        if p['lightD'] <= 0 or p['lightD'] > span - 1.0:
            e.append('Furos de alívio: Ø tem de ser > 0 e <= %.1f mm (ou põe 0 furos).' % max(0.0, span - 1.0))
        elif p['lightN'] > 1 and 2 * math.pi * d['lightR'] / p['lightN'] < p['lightD'] + 1.0:
            e.append('Demasiados furos de alívio para o Ø escolhido.')
    if p['hubBoltN'] > 0:
        rc = p['hubBoltC'] / 2.0
        hr = p['hubBoltD'] / 2.0
        if p['hubBoltD'] <= 0 or rc - hr < rb + 0.8 or rc + hr > d['webOut'] - 0.5:
            e.append('Furos de fixação: o círculo tem de ficar entre o furo do eixo e o aro.')
        if d['lights'] and abs(rc - d['lightR']) < (hr + p['lightD'] / 2.0 + 0.5):
            e.append('Furos de fixação e de alívio sobrepõem-se.')
        if d['spokes'] and rc + hr > d['hubR'] - 0.5:
            e.append('Com raios, os furos de fixação têm de ficar dentro do cubo '
                     '(círculo de furação + Ø do furo < Ø do cubo - 1 mm).')

    # --- molde
    if p['clr'] > p['lipH']:
        e.append('Folga de encaixe exagerada.')
    bp = bolt_plan(p, d)
    if bp['n'] > 0:
        need = max(bp['hole'] + 3.0, bp['washD'] + 1.0)
        if p['wall'] < need:
            e.append('Com parafusos %s a parede do anel tem de ter pelo menos %.1f mm '
                     '(para caber a anilha). Aumenta a parede ou escolhe um parafuso mais pequeno.'
                     % (bp['size'], need))
        if bp['length'] is None:
            e.append('Não há parafuso %s comercial com o comprimento necessário (%.0f mm).'
                     % (bp['size'], bp['lmin']))
        elif p['nutTrap'] and p['baseT'] < bp['base_need'] - 1e-6:
            e.append('Para embutir a porca com um parafuso %s x %d mm a base tem de ter pelo menos '
                     '%.1f mm de espessura (tem %.1f). Aumenta a base no separador Molde '
                     'ou desliga "Porca embutida na base".'
                     % (bp['size'], bp['length'], math.ceil(bp['base_need'] * 2) / 2.0, p['baseT']))
    if d['free'] - 0.4 < 1.5:
        e.append('Fica muito pouco espaço para vazar o silicone nas bordas (%.1f mm): '
                 'reduz os dentes, o piso ou a redução nas bordas.' % max(0.0, d['free']))
    else:
        hm = hole_max(d)
        room = ('na face de cima do pneu há %.1f mm de silicone entre a jante (Ø%.1f) e o bordo do pneu (Ø%.1f)'
                % (d['topR'] - d['Rr'] - d['teethH'], 2 * d['Rr'], 2 * d['topR']))
        pd, vd = pour_d(p, d), vent_d(p, d)
        if pd < 1.5:
            e.append('O furo de vazamento tem de ter pelo menos 1.5 mm.')
        elif pd > hm + 1e-6:
            e.append('Furo de vazamento de Ø%.1f mm não cabe: %s. Mais largo, abria por cima da jante e o '
                     'silicone espalhava-se pela face dela. Usa Ø ≤ %.1f mm%s, ou mais silicone (Ø da jante menor).'
                     % (pd, room, math.floor(hm * 2) / 2.0, (' (ou M%d)' % int(hm)) if hm >= 3 else ''))
        if p['ventN'] > 0:
            if vd < 0.8:
                e.append('Os respiros têm de ter pelo menos 0.8 mm.')
            elif vd > hm + 1e-6:
                e.append('Respiros de Ø%.1f mm não cabem: %s. Usa Ø ≤ %.1f mm.' % (vd, room, math.floor(hm * 2) / 2.0))
        lh = lid_holes(p, d)
        if d['ribsAtTop']:
            # os furos ficam entre as ranhuras do piso: têm de caber no espaço entre duas ranhuras
            if pd <= hm and pd > lh['gap']:
                e.append('Furo de vazamento de Ø%.1f mm não cabe entre as ranhuras do piso (espaço de %.1f mm): '
                         'usa Ø ≤ %.1f mm ou menos ranhuras.' % (pd, max(0.0, lh['gap']), math.floor(lh['gap'] * 2) / 2.0))
            if p['ventN'] > 0 and vd <= hm and vd > lh['gap']:
                e.append('Respiros de Ø%.1f mm não cabem entre as ranhuras do piso.' % vd)
            if p['pourN'] + p['ventN'] > lh['slots']:
                e.append('Há %d furos na tampa mas só %d espaços entre as ranhuras do piso: furos de vazamento '
                         '+ respiros ≤ %d.' % (p['pourN'] + p['ventN'], lh['slots'], lh['slots']))
        else:
            circ = 2 * math.pi * d['pourR']
            need = p['pourN'] * (pd * 2) + p['ventN'] * vd + (p['pourN'] + p['ventN']) * 1.0   # funil = 2 × Ø
            if pd <= hm and need > circ:
                e.append('Furos a mais na tampa: %d de vazamento (funil Ø%.1f) e %d respiros não cabem à volta '
                         '(perímetro %.0f mm). Reduz o n.º de furos ou o Ø.' % (p['pourN'], pd * 2, p['ventN'], circ))
    return e


# ---------------------------------------------------------------------------
# Geometria (TemporaryBRepManager) - tudo em cm
# ---------------------------------------------------------------------------
class Geo:
    def __init__(self):
        self.t = adsk.fusion.TemporaryBRepManager.get()

    def _bool(self, a, b, kind):
        if not self.t.booleanOperation(a, b, kind):
            raise RuntimeError('Falhou uma operação booleana.')
        return a

    def union(self, a, b):
        return self._bool(a, b, adsk.fusion.BooleanTypes.UnionBooleanType)

    def cut(self, a, b):
        return self._bool(a, b, adsk.fusion.BooleanTypes.DifferenceBooleanType)

    def inter(self, a, b):
        return self._bool(a, b, adsk.fusion.BooleanTypes.IntersectionBooleanType)

    def copy(self, b):
        return self.t.copy(b)

    def _merge(self, tools):
        """Junta várias ferramentas simples num só corpo (rápido: são peças pequenas e separadas)."""
        tools = [t for t in tools if t is not None]
        if not tools:
            return None
        tool = tools[0]
        for t in tools[1:]:
            self.union(tool, t)
        return tool

    def union_all(self, target, tools):
        tool = self._merge(tools)
        if target is None or tool is None:
            return target if tool is None else tool
        return self.union(target, tool)

    def cut_all(self, target, tools):
        tool = self._merge(tools)
        return target if tool is None else self.cut(target, tool)

    def move(self, b, dx, dy, dz):
        m = adsk.core.Matrix3D.create()
        m.translation = V(dx, dy, dz)
        self.t.transform(b, m)
        return b

    def cyl(self, r, z0, z1, x=0.0, y=0.0):
        return self.t.createCylinderOrCone(P(x, y, z0), r, P(x, y, z1), r)

    def cone(self, r0, z0, r1, z1, x=0.0, y=0.0):
        return self.t.createCylinderOrCone(P(x, y, z0), r0, P(x, y, z1), r1)

    def ring(self, ri, ro, z0, z1):
        b = self.cyl(ro, z0, z1)
        if ri > 0:
            self.cut(b, self.cyl(ri, z0 - 0.1, z1 + 0.1))
        return b

    def box(self, cx, cy, cz, ang, length, width, height):
        ld = V(math.cos(ang), math.sin(ang), 0)
        wd = V(-math.sin(ang), math.cos(ang), 0)
        obb = adsk.core.OrientedBoundingBox3D.create(P(cx, cy, cz), ld, wd, length, width, height)
        return self.t.createBox(obb)

    def radial_box(self, r0, r1, ang, width, z0, z1):
        rc = (r0 + r1) / 2.0
        return self.box(rc * math.cos(ang), rc * math.sin(ang), (z0 + z1) / 2.0,
                        ang, r1 - r0, width, z1 - z0)

    def prism(self, kind, s, flat, z0, z1, grow=0.0):
        """Prisma com a forma do furo do eixo (redondo, hexagonal ou D).
        s = diâmetro / entre faces; grow = acrescento ao raio (negativo para o pino)."""
        h = z1 - z0
        zc = (z0 + z1) / 2.0
        r = s / 2.0 + grow
        if kind == BORE_TYPES[1]:
            af = 2.0 * r
            body = None
            for k in range(3):
                b = self.box(0, 0, zc, math.radians(60 * k), af * 2.0, af, h)
                body = b if body is None else self.inter(body, b)
            return body
        body = self.cyl(r, z0, z1)
        if kind == BORE_TYPES[2] and flat > 0:
            xf = r - flat                    # posição do plano (x)
            big = 2.0 * r + 1.0
            keep = self.box((xf - big) / 2.0, 0, zc, 0, xf + big, big * 2.0, h + 0.2)
            self.inter(body, keep)
        return body


def build_tread_ribs(g, p, d, Re, Rt, W, treadDp):
    """Nervuras do anel do molde que formam as ranhuras do piso (cm).
    Devolve um único corpo (ainda por recortar pela forma do pneu) ou None."""
    tt = p['treadType']
    w = mm(p['treadW'])
    r0 = Re - treadDp - mm(0.3)          # um pouco mais fundo que a ranhura (é recortado depois)
    r1 = Rt + mm(0.6)
    L = r1 - r0
    rc = (r0 + r1) / 2.0
    t = math.radians(p['treadAngle'])
    parts = []

    def strip(a, zc, tang_off, ang, length):
        """Faixa inclinada 'ang' em relação ao eixo, centrada em (ângulo a, z = zc)."""
        a2 = a + tang_off / rc
        u = V(math.cos(a2), math.sin(a2), 0)
        v = V(-math.sin(a2), math.cos(a2), 0)
        n = V(v.x * math.cos(ang), v.y * math.cos(ang), -math.sin(ang))   # largura da faixa
        ctr = P(rc * u.x, rc * u.y, zc)
        obb = adsk.core.OrientedBoundingBox3D.create(ctr, u, n, L, w, length)
        return g.t.createBox(obb)

    if tt in TREAD_AROUND:
        los, his = [], []
        for j in range(p['treadN']):
            a = 2.0 * math.pi * j / p['treadN']
            if tt in ('Ranhuras axiais', 'Blocos'):
                parts.append(g.radial_box(r0, r1, a, w, -0.1, W + 0.1))
            elif tt == 'Diagonais':
                parts.append(strip(a, W / 2.0, 0.0, t, W / math.cos(t) + 2 * w))
            else:   # chevron: duas meias faixas que se encontram no meio
                off = -(W / 4.0) * math.tan(t)
                los.append(strip(a, W / 4.0, off, t, (W / 2.0) / math.cos(t) + w))
                his.append(strip(a, 3 * W / 4.0, off, -t, (W / 2.0) / math.cos(t) + w))
        if los:
            # cada metade é aparada de uma só vez (em vez de uma interseção por faixa)
            lo = g._merge(los)
            g.inter(lo, g.cyl(r1 + 0.1, -0.1, W / 2.0))
            hi = g._merge(his)
            g.inter(hi, g.cyl(r1 + 0.1, W / 2.0, W + 0.1))
            parts += [lo, hi]
    if tt in TREAD_CIRC:
        n = p['treadCircN']
        for k in range(n):
            z = W * (k + 1) / (n + 1.0)
            parts.append(g.cyl(r1, z - w / 2.0, z + w / 2.0))

    return g._merge(parts)


def build_bodies(p, preview=False):
    """Constrói todos os corpos temporários. Devolve lista de grupos e info.
    preview=True: versão mais leve para a pré-visualização (perfil com menos troços, sem fixação)."""
    g = Geo()
    d = derived(p)
    c = mm   # alias

    W = c(p['width'])
    Rt, Rr, Rm = c(d['Rt']), c(d['Rr']), c(d['Rm'])
    rimT, webT = c(p['rimT']), c(p['webT'])
    hubR = c(d['hubR'])
    hz0, hz1, prot = c(d['hz0']), c(d['hz1']), c(d['prot'])
    lipH, baseT, lidT, clr = c(p['lipH']), c(p['baseT']), c(p['lidT']), c(p['clr'])
    teethH, treadDp = c(d['teethH']), c(d['treadDp'])
    boreS, flatD, boreClr = c(p['boreS']), c(p['flatD']), c(p['boreClr'])
    kind = p['boreType']
    out = Rr + teethH + 0.1          # raio "fora da jante" para cortes

    zlo, zhi = min(0.0, hz0), max(W, hz1)

    # ------------------------------------------------------------- JANTE
    rim = g.ring(Rr - rimT, Rr, 0.0, W)
    wz0, wz1 = W / 2.0 - webT / 2.0, W / 2.0 + webT / 2.0
    r_in, r_out = hubR - c(0.3), Rr - rimT + c(0.3)    # raios entram um pouco no cubo e no aro
    if d['spokes']:
        sw = c(p['spokeW'])
        spokes = []
        for i in range(p['spokeN']):
            a0 = 2.0 * math.pi * i / p['spokeN']
            if p['rimStyle'] == 'Raios retos':
                spokes.append(g.radial_box(r_in, r_out, a0, sw, wz0, wz1))
            else:
                # raio inclinado: segmento reto do cubo (ângulo a0) ao aro (ângulo a0 + inclinação)
                a1 = a0 + math.radians(p['spokeSweep'])
                x0, y0 = r_in * math.cos(a0), r_in * math.sin(a0)
                x1, y1 = r_out * math.cos(a1), r_out * math.sin(a1)
                ln = math.hypot(x1 - x0, y1 - y0)
                ang = math.atan2(y1 - y0, x1 - x0)
                spokes.append(g.box((x0 + x1) / 2.0, (y0 + y1) / 2.0, W / 2.0, ang, ln, sw, webT))
        g.union_all(rim, spokes)
    else:
        # disco (com furos, cheio ou flange)
        g.union(rim, g.ring(hubR - EPS, Rr - rimT + EPS, wz0, wz1))
    g.union(rim, g.cyl(hubR, hz0, hz1))

    # dentes axiais (opcional) - juntos num só corpo e depois uma única união
    if p['teethN'] > 0:
        g.union_all(rim, [g.radial_box(Rr - c(0.5), Rr + teethH, 2.0 * math.pi * i / p['teethN'],
                                       c(p['teethW']), 0.0, W) for i in range(p['teethN'])])

    # Todos os cortes da jante vão para uma lista e são feitos de uma vez:
    # juntar ferramentas simples é rápido; cortar a jante dezenas de vezes é lento.
    cuts = []

    # rasgos em fechadura (atravessam toda a largura)
    if p['keyN'] > 0:
        rb = Rr - c(p['keyDepth'])
        for i in range(p['keyN']):
            a = key_angle(p, i)
            cuts.append(g.radial_box(rb, out, a, c(p['keyNeck']), -0.1, W + 0.1))
            cuts.append(g.cyl(c(p['keyBulb']) / 2.0, -0.1, W + 0.1, rb * math.cos(a), rb * math.sin(a)))

    # abas laterais rebaixadas (opcional)
    if d['sideOn']:
        sT, sH = c(p['sideT']), c(p['sideH'])
        cuts.append(g.ring(Rr - sH, out, -0.1, sT))
        cuts.append(g.ring(Rr - sH, out, W - sT, W + 0.1))

    # furos radiais cegos na parede exterior do aro
    if p['radN'] > 0:
        hr = c(p['radD']) / 2.0
        r0 = Rr - c(p['radDp'])
        for a, z_mm in rad_holes(p):
            ca, sa = math.cos(a), math.sin(a)
            z = c(z_mm)
            cuts.append(g.t.createCylinderOrCone(P(r0 * ca, r0 * sa, z), hr, P(out * ca, out * sa, z), hr))

    # canal central (opcional; corta também os dentes)
    if p['grooveD'] > 0:
        gw = c(p['grooveW'])
        cuts.append(g.ring(Rr - c(p['grooveD']), out, W / 2.0 - gw / 2.0, W / 2.0 + gw / 2.0))

    # furos de alívio no disco (só no tipo "Disco com furos de alívio")
    if d['lights']:
        rl = c(d['lightR'])
        for i in range(p['lightN']):
            a = 2.0 * math.pi * (i + 0.5) / p['lightN']
            cuts.append(g.cyl(c(p['lightD']) / 2.0, zlo - 0.1, zhi + 0.1, rl * math.cos(a), rl * math.sin(a)))

    # furos de fixação no cubo
    if p['hubBoltN'] > 0:
        rc = c(p['hubBoltC']) / 2.0
        for i in range(p['hubBoltN']):
            a = 2.0 * math.pi * i / p['hubBoltN']
            cuts.append(g.cyl(c(p['hubBoltD']) / 2.0, zlo - 0.1, zhi + 0.1, rc * math.cos(a), rc * math.sin(a)))

    # parafuso de aperto: furo radial na parte do cubo que sai para fora (lado de baixo),
    # virado para +X, que é onde fica o plano do furo em D
    if p['setScrew'] and not d['flange'] and prot > 0:
        zs = hz0 / 2.0
        sr = c(SET_SCREWS[p['setScrewSize']]) / 2.0
        cuts.append(g.t.createCylinderOrCone(P(0, 0, zs), sr, P(hubR + 0.1, 0, zs), sr))

    # furo do eixo
    cuts.append(g.prism(kind, boreS, flatD, zlo - 0.1, zhi + 0.1, grow=boreClr))
    g.cut_all(rim, cuts)

    # ------------------------------------------------------------- peça de teste de encaixe do cubo
    # Só o cubo (furo do eixo, parafuso de aperto e, na flange, os furos de fixação), ao lado da roda.
    hub_test = None
    if p['makeHubTest']:
        rT = hubR
        if p['hubBoltN'] > 0:
            rT = max(rT, c(p['hubBoltC'] / 2.0 + p['hubBoltD'] / 2.0 + 2.0))
        rT = min(rT, Rr - rimT - c(0.3))
        hub_test = g.copy(rim)
        g.inter(hub_test, g.cyl(rT, zlo - 0.1, zhi + 0.1))
        g.move(hub_test, Rm + rT + c(15.0), 0, 0)

    # ------------------------------------------------------------- forma exterior do pneu
    Re = c(d['Re'])
    _shapes = {}

    ch = c(p['edgeChamfer'])

    def tire_shape(inset=0.0):
        """Sólido de revolução com o perfil exterior do pneu (z = 0..W), encolhido 'inset' cm.
        A forma exterior (inset 0) leva o chanfro das bordas. Cada variante é construída uma vez
        e depois copiada."""
        if inset not in _shapes:
            if not d['moto']:
                shape = g.cyl(Rt - inset, 0.0, W)
            else:
                n = PROFILE_SEGMENTS_PREVIEW if preview else PROFILE_SEGMENTS
                segs = []
                for i in range(n):
                    z0 = p['width'] * i / n
                    z1 = p['width'] * (i + 1) / n
                    segs.append(g.cone(c(profile_r(p, d, z0)) - inset, c(z0),
                                       c(profile_r(p, d, z1)) - inset, c(z1)))
                shape = g.union_all(None, segs)
            if inset == 0.0 and ch > 0:
                # chanfro a 45° nas duas bordas: o pneu não rasga ao desmoldar nem desfia nas curvas.
                # Cada "limitador" é um cone que começa em (Re - ch) na face e abre a 45°.
                hc = (Rt - Re) + ch + 0.1
                big = Rt + 0.2
                lo = g.cone(Re - ch - 0.01, -0.01, Re - ch + hc, hc)
                if hc < W:
                    g.union(lo, g.cyl(big, hc - EPS, W + 0.1))
                hi = g.cone(Re - ch - 0.01, W + 0.01, Re - ch + hc, W - hc)
                if hc < W:
                    g.union(hi, g.cyl(big, -0.1, W - hc + EPS))
                g.inter(shape, lo)
                g.inter(shape, hi)
            _shapes[inset] = shape
        return g.copy(_shapes[inset])

    # ------------------------------------------------------------- ANEL
    ring = g.cyl(Rm, -lipH, W + lipH)
    g.cut(ring, g.cyl(Re, -lipH - 0.1, W + lipH + 0.1))
    g.cut(ring, tire_shape())
    if d['tread']:
        ribs = build_tread_ribs(g, p, d, Re, Rt, W, treadDp)
        if ribs is not None:
            g.inter(ribs, g.cyl(Rt + c(0.6), 0.0, W))       # só dentro da largura do pneu
            g.cut(ribs, tire_shape(treadDp))                # profundidade acompanha o perfil
            g.union(ring, ribs)
    ring_full = g.copy(ring)

    # ------------------------------------------------------------- PNEU (silicone)
    tire_in = Rr - c(d['reach']) - c(0.2)
    tire = tire_shape()
    g.cut(tire, g.cyl(tire_in, -0.1, W + 0.1))
    g.cut(tire, g.copy(rim))
    if d['tread']:
        g.cut(tire, ring_full)
    try:
        volume = tire.volume          # cm3
    except Exception:
        volume = 0.0

    # ------------------------------------------------------------- parafusos do molde
    bp = bolt_plan(p, d)
    bolts = []
    nb = bp['n']
    if nb > 0:
        rbolt = (Rt + Rm) / 2.0
        for i in range(nb):
            # desfasamento 90/n garante que nenhum parafuso cai no plano de corte do anel (y = 0)
            a = math.radians(90.0 / nb + 360.0 * i / nb)
            bolts.append((rbolt * math.cos(a), rbolt * math.sin(a)))
    boltR = c(bp['hole']) / 2.0

    zB0 = -lipH - baseT
    zL1 = W + lipH + lidT

    # ------------------------------------------------------------- BASE
    base = g.cyl(Rm, zB0, -lipH)
    g.union(base, g.cyl(Re - clr, -lipH - EPS, 0.0))
    if prot > 0:
        g.cut(base, g.cyl(hubR + clr, -prot, 0.1))
    g.union(base, g.prism(kind, boreS, flatD, -prot - EPS, zL1, grow=-clr))
    base_cuts = []
    for (x, y) in bolts:
        base_cuts.append(g.cyl(boltR, zB0 - 0.1, 0.1, x, y))
        if p['nutTrap']:
            # caixa hexagonal por baixo da base, com folga, um dos lados virado para o centro
            nut = g.prism(BORE_TYPES[1], c(bp['nutS']), 0, zB0 - 0.1, zB0 + c(bp['pocket']), grow=clr)
            m = adsk.core.Matrix3D.create()
            m.setToRotation(math.atan2(y, x), V(0, 0, 1), P(0, 0, 0))
            g.t.transform(nut, m)
            base_cuts.append(g.move(nut, x, y, 0))
    g.cut_all(base, base_cuts)

    # ------------------------------------------------------------- ANEL (furos + metades)
    g.cut_all(ring, [g.cyl(boltR, -lipH - 0.1, W + lipH + 0.1, x, y) for (x, y) in bolts])
    if p['split']:
        big = Rm + 1.0
        hA = g.copy(ring)
        g.inter(hA, g.box(0, big / 2.0, W / 2.0, 0, 2 * big, big, W + 2 * lipH + 1.0))
        hB = ring
        g.inter(hB, g.box(0, -big / 2.0, W / 2.0, 0, 2 * big, big, W + 2 * lipH + 1.0))
        ring_parts = [(hA, 'Anel A'), (hB, 'Anel B')]
    else:
        ring_parts = [(ring, 'Anel')]

    # ------------------------------------------------------------- TAMPA
    lid = g.cyl(Rm, W + lipH, zL1)
    g.union(lid, g.cyl(Re - clr, W, W + lipH + EPS))
    lid_cuts = []
    if prot > 0:
        lid_cuts.append(g.cyl(hubR + clr, W - 0.1, W + prot))
    lid_cuts.append(g.cyl(c(bore_circ_r(p)) + clr, W - 0.1, zL1 + 0.1))   # passagem do pino
    for (x, y) in bolts:
        lid_cuts.append(g.cyl(boltR, W + lipH - 0.1, zL1 + 0.1, x, y))
    rp = c(d['pourR'])
    pr = c(pour_d(p, d)) / 2.0
    fdep = min(0.7 * lidT, pr * 1.5)
    lh = lid_holes(p, d)                          # ângulos: entre as ranhuras do piso, se as houver
    for a in lh['pour']:
        x, y = rp * math.cos(a), rp * math.sin(a)
        lid_cuts.append(g.cyl(pr, W - 0.1, zL1 + 0.1, x, y))
        lid_cuts.append(g.cone(pr, zL1 - fdep, pr * 2.0, zL1 + EPS, x, y))      # funil
    vr = c(vent_d(p, d)) / 2.0 if p['ventD'] > 0 else c(0.75)
    for a in lh['vent']:
        lid_cuts.append(g.cyl(vr, W - 0.1, zL1 + 0.1, rp * math.cos(a), rp * math.sin(a)))
    if p['keyVents'] and p['keyN'] > 0:
        rb = Rr - c(p['keyDepth'])
        kvr = min(vr, c(p['keyBulb']) / 2.0 * 0.8)
        for i in range(p['keyN']):
            a = key_angle(p, i)
            lid_cuts.append(g.cyl(kvr, W - 0.1, zL1 + 0.1, rb * math.cos(a), rb * math.sin(a)))
    g.cut_all(lid, lid_cuts)

    # ------------------------------------------------------------- PARAFUSOS, PORCAS E ANILHAS
    screws, nuts, washers = [], [], []
    hw_top, hw_bot = [], []            # para a vista explodida (sobem com a tampa / descem com a base)
    if p['makeHardware'] and bolts and bp['length'] and not preview:
        b = bp
        dn, L = c(b['d']), c(b['length'])
        hd, hh = c(b['headD']), c(b['d'])
        wT, wD, wI = c(b['washT']), c(b['washD']), c(b['d'] + 0.2)
        nS, nH = c(b['nutS']), c(b['nutH'])
        zh = zL1 + wT                  # face de baixo da cabeça
        tag = '%sx%d' % (b['size'], b['length'])

        def hex_at(af, z0, z1, x, y, ang):
            h = g.prism(BORE_TYPES[1], af, 0, z0, z1)
            m = adsk.core.Matrix3D.create()
            m.setToRotation(ang, V(0, 0, 1), P(0, 0, 0))
            g.t.transform(h, m)
            return g.move(h, x, y, 0)

        def washer(z0, x, y):
            w = g.cyl(wD / 2.0, z0, z0 + wT, x, y)
            return g.cut(w, g.cyl(wI / 2.0, z0 - 0.1, z0 + wT + 0.1, x, y))

        for i, (x, y) in enumerate(bolts):
            ang = math.atan2(y, x)
            k = i + 1
            # parafuso de cabeça cilíndrica com sextavado interior
            s = g.cyl(hd / 2.0, zh, zh + hh, x, y)
            g.cut(s, hex_at(c(b['sock']), zh + hh * 0.4, zh + hh + 0.1, x, y, ang))
            g.union(s, g.cyl(dn / 2.0, zh - L, zh + EPS, x, y))
            screws.append((s, 'Parafuso %s #%d' % (tag, k)))
            wtop = washer(zL1, x, y)
            washers.append((wtop, 'Anilha %s #%d (cabeça)' % (b['size'], k)))
            hw_top += [s, wtop]
            # porca (e anilha, se a porca não estiver embutida)
            if p['nutTrap']:
                nz1 = zB0 + c(b['pocket'])
            else:
                wbot = washer(zB0 - wT, x, y)
                washers.append((wbot, 'Anilha %s #%d (porca)' % (b['size'], k)))
                hw_bot.append(wbot)
                nz1 = zB0 - wT
            nut = hex_at(nS, nz1 - nH, nz1, x, y, ang)
            g.cut(nut, g.cyl(dn / 2.0, nz1 - nH - 0.1, nz1 + 0.1, x, y))
            nuts.append((nut, 'Porca %s #%d' % (b['size'], k)))
            hw_bot.append(nut)

    # ------------------------------------------------------------- vista explodida
    if p['explode']:
        dz = W / 2.0 + lipH + 2.0
        g.move(base, 0, 0, -dz)
        g.move(lid, 0, 0, dz)
        if p['split']:
            g.move(ring_parts[0][0], 0, Rm * 0.6, 0)
            g.move(ring_parts[1][0], 0, -Rm * 0.6, 0)
        # parafusos e anilhas de cima saem pela tampa; porcas e anilhas de baixo descem com a base
        lift = dz + c(bp['length'] or 0) * 0.6
        for hwb in hw_top:
            g.move(hwb, 0, 0, lift)
        for hwb in hw_bot:
            g.move(hwb, 0, 0, -dz - 1.0)

    # (nome do componente, corpos, tipo: False = peça | True = molde (transparente) | 'steel', exportar STL?)
    groups = [('Jante', [(rim, 'Jante')], False, True)]
    if hub_test is not None:
        groups.append(('Teste de encaixe (cubo)', [(hub_test, 'Teste de encaixe')], False, True))
    if p['makeTire']:
        groups.append(('Pneu (silicone)', [(tire, 'Pneu')], False, False))
    groups += [
        ('Molde - Base', [(base, 'Base')], True, True),
        ('Molde - Anel', ring_parts, True, True),
        ('Molde - Tampa', [(lid, 'Tampa')], True, True),
    ]
    if screws:
        groups += [
            ('Fixação - Parafusos', screws, 'steel', False),
            ('Fixação - Porcas', nuts, 'steel', False),
            ('Fixação - Anilhas', washers, 'steel', False),
        ]
    return groups, {'volume': volume}


def _unique_body_name(comp, base):
    name, k = base, 2
    while comp.bRepBodies.itemByName(name):
        name = '%s (%d)' % (base, k)
        k += 1
    return name


def _add_bodies(comp, parametric, bodies, feat_name, material=None):
    """Adiciona [(corpo temporário, nome, é molde?)] ao componente, com o material físico dado.
    Devolve os nomes finais."""
    bf = None
    if parametric:
        bf = comp.features.baseFeatures.add()
        bf.startEdit()
    names = []
    for tb, name, is_mold in bodies:
        body = comp.bRepBodies.add(tb, bf) if bf else comp.bRepBodies.add(tb)
        final = _unique_body_name(comp, name)
        try:
            body.name = final
        except Exception:
            final = body.name
        names.append((final, is_mold))
    if bf:
        bf.finishEdit()
        try:
            bf.name = feat_name
        except Exception:
            pass
    steel = None
    for final, kind in names:
        try:
            body = comp.bRepBodies.itemByName(final)
            if material is not None:
                try:
                    body.material = material
                except Exception:
                    log('material %s falhou em %s:\n%s' % (material.name, final, traceback.format_exc()))
            if kind == 'steel':
                if steel is None:
                    steel = steel_appearance(comp.parentDesign)
                if steel:
                    body.appearance = steel
            elif kind:
                body.opacity = 0.35
        except Exception:
            pass
    return [n for n, _ in names]


def steel_appearance(design):
    """Aparência de aço da biblioteca do Fusion (copiada para o design). None se não existir."""
    name = 'Aço (fixação do molde)'
    try:
        ap = design.appearances.itemByName(name)
        if ap:
            return ap
        app = adsk.core.Application.get()
        for lib_name in ('Fusion Appearance Library', 'Fusion 360 Appearance Library'):
            lib = app.materialLibraries.itemByName(lib_name)
            if not lib:
                continue
            for src in ('Steel - Satin', 'Steel - Polished', 'Steel'):
                a = lib.appearances.itemByName(src)
                if a:
                    return design.appearances.addByCopy(a, name)
    except Exception:
        pass
    return None


def add_to_design(design, p, groups):
    """Assembly: componente principal + 1 subcomponente por peça.
    Part Design (só permite 1 componente): todos os corpos no componente ativo."""
    root = design.rootComponent
    parametric = design.designType == adsk.fusion.DesignTypes.ParametricDesignType
    title = 'Roda Ø%gx%g (jante Ø%g)' % (p['tireD'], p['width'], p['rimD'])

    created = []   # (component, [nomes dos corpos], exportar?, nome do grupo)
    mats = MaterialPicker(design, p)
    global _last_missing_materials
    _last_missing_materials = mats.missing     # lista preenchida à medida que se procuram materiais
    top = None
    try:
        top = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()).component
        top.name = title
    except Exception:
        top = None

    if top is not None:
        for comp_name, bodies, is_mold, export in groups:
            comp = top.occurrences.addNewComponent(adsk.core.Matrix3D.create()).component
            comp.name = comp_name
            names = _add_bodies(comp, parametric, [(tb, n, is_mold) for tb, n in bodies], comp_name,
                                mats.for_group(comp_name, is_mold))
            created.append((comp, names, export, comp_name))
        return title, created

    # documento Part: um só componente, corpos com o nome da peça
    comp = design.activeComponent or root
    for comp_name, bodies, is_mold, export in groups:
        items = []
        for tb, n in bodies:
            if is_mold == 'steel':
                label = n                      # já tem o nome completo (ex.: "Parafuso M3x40 #1")
            elif len(bodies) == 1:
                label = comp_name
            else:
                label = '%s %s' % (comp_name, n.split()[-1])
            items.append((tb, label, is_mold))
        names = _add_bodies(comp, parametric, items, comp_name, mats.for_group(comp_name, is_mold))
        created.append((comp, names, export, comp_name))
    return title + ' (corpos em "%s")' % comp.name, created


_last_missing_materials = []


def mass_report(p, created):
    """Massas (g) por tipo de peça, calculadas pelo Fusion com os materiais atribuídos."""
    tot = {'Jante': 0.0, 'Pneu': 0.0, 'Molde': 0.0, 'Fixação': 0.0}
    for comp, names, _export, grp in created:
        if grp.startswith('Teste'):
            continue                                   # a peça de teste não conta para a massa da roda
        key = ('Pneu' if grp.startswith('Pneu') else 'Molde' if grp.startswith('Molde')
               else 'Fixação' if grp.startswith('Fixação') else 'Jante')
        for n in names:
            try:
                tot[key] += comp.bRepBodies.itemByName(n).physicalProperties.mass * 1000.0
            except Exception:
                pass
    lines = ['Massas calculadas pelo Fusion:']
    if tot['Jante']:
        lines.append('  Jante: %.0f g (%s%s)' % (tot['Jante'], p['rimMat'],
                                                   '' if p['rimMat'] in METAL_MATERIALS else ' maciço'))
    if tot['Pneu']:
        lines.append('  Pneu: %.0f g (silicone)' % tot['Pneu'])
    if tot['Jante'] and tot['Pneu']:
        lines.append('  Roda completa: ~%.0f g' % (tot['Jante'] + tot['Pneu']))
    if tot['Molde']:
        lines.append('  Molde: %.0f g de %s se fosse maciço (com 20%% de enchimento gasta ~%.0f g)'
                     % (tot['Molde'], p['moldMat'], tot['Molde'] * 0.45))
    if tot['Fixação']:
        lines.append('  Parafusos, porcas e anilhas: %.0f g' % tot['Fixação'])
    if _last_missing_materials:
        lines.append('  (Não encontrei nas bibliotecas do Fusion: %s - essas peças ficaram com o '
                     'material por defeito.)' % ', '.join(_last_missing_materials))
    return '\n'.join(lines) + '\n\n'


# Materiais físicos: nomes a procurar nas bibliotecas do Fusion, por ordem de preferência
MATERIAL_SEARCH = {
    'PLA': ['PLA', 'Polylactic Acid', 'PLA Plastic'],
    'PETG': ['PETG', 'PET', 'Polyethylene Terephthalate'],
    'ABS': ['ABS Plastic', 'ABS'],
    'Nylon (PA)': ['Nylon 6/6', 'Nylon 6', 'Nylon', 'Polyamide'],
    'TPU': ['TPU', 'Thermoplastic Polyurethane', 'Polyurethane'],
    'Silicone': ['Silicone', 'Silicone Rubber', 'Rubber, Silicone', 'Rubber'],
    'Aço': ['Steel', 'Steel, Alloy', 'Stainless Steel AISI 304', 'Stainless Steel'],
    'Alumínio 6061': ['Aluminum 6061', 'Aluminum 6061-T6', 'Aluminum, 6061-T6', 'Aluminum'],
    'Alumínio 7075': ['Aluminum 7075-T6', 'Aluminum 7075', 'Aluminum, 7075-T6', 'Aluminum'],
    'Aço inox': ['Stainless Steel AISI 304', 'Stainless Steel 304', 'Stainless Steel', 'Steel'],
    'Titânio': ['Titanium 6Al-4V', 'Titanium, Ti-6Al-4V', 'Titanium'],
}
class MaterialPicker:
    """Procura os materiais nas bibliotecas do Fusion (uma vez) e copia-os para o design."""

    def __init__(self, design, p):
        self.design = design
        self.p = p
        self.cache = {}
        self.missing = []
        self._index = None

    def _lib_index(self):
        if self._index is None:
            self._index = {}
            try:
                libs = adsk.core.Application.get().materialLibraries
                for i in range(libs.count):
                    lib = libs.item(i)
                    try:
                        mats = lib.materials
                    except Exception:
                        continue
                    for j in range(mats.count):
                        m = mats.item(j)
                        self._index.setdefault(m.name.lower(), m)
            except Exception:
                log('materiais: erro a ler bibliotecas:\n' + traceback.format_exc())
        return self._index

    def get(self, key):
        if key in self.cache:
            return self.cache[key]
        found = None
        try:
            idx = self._lib_index()
            names = MATERIAL_SEARCH.get(key, [key])
            for want in names:                                   # nome exato
                found = idx.get(want.lower())
                if found:
                    break
            if not found:                                        # nome que contém a palavra inteira
                for want in names:                               # ("PLA" não pode apanhar "Plaster")
                    rx = re.compile(r'(^|[^a-z0-9])' + re.escape(want.lower()) + r'($|[^a-z0-9])')
                    hits = sorted((n for n in idx if rx.search(n)), key=lambda n: (not n.startswith(want.lower()), len(n)))
                    if hits:
                        found = idx[hits[0]]
                        break
            if found:
                local = self.design.materials.itemByName(found.name)
                found = local or self.design.materials.addByCopy(found, found.name)
                log('material %s -> %s' % (key, found.name))
            else:
                self.missing.append(key)
                log('material %s nao encontrado nas bibliotecas' % key)
        except Exception:
            log('material %s ERRO:\n%s' % (key, traceback.format_exc()))
            found = None
        self.cache[key] = found
        return found

    def for_group(self, comp_name, kind):
        if not self.p.get('applyMaterials', True):
            return None
        if kind == 'steel':
            return self.get('Aço')
        if kind:                                   # peças do molde
            return self.get(self.p['moldMat'])
        if comp_name.startswith('Pneu'):
            return self.get('Silicone')
        return self.get(self.p['rimMat'])


def export_stl(design, created, folder):
    em = design.exportManager
    n = 0
    for comp, names, export, _grp in created:
        if not export:
            continue
        for bname in names:
            body = comp.bRepBodies.itemByName(bname)
            if not body:
                continue
            fname = re.sub(r'[^A-Za-z0-9_\-]+', '_', bname).strip('_')
            opts = em.createSTLExportOptions(body, os.path.join(folder, fname + '.stl'))
            opts.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
            em.execute(opts)
            n += 1
    return n


# ---------------------------------------------------------------------------
# UI
# ---------------------------------------------------------------------------
def _add_param(ch, d, v):
    if d['kind'] == 'len':
        inp = ch.addValueInput(d['id'], d['label'], 'mm', adsk.core.ValueInput.createByReal(mm(v)))
    elif d['kind'] == 'int':
        v = max(d['lo'], min(d['hi'], int(v)))          # valores guardados podem estar fora dos limites
        inp = ch.addIntegerSpinnerCommandInput(d['id'], d['label'], d['lo'], d['hi'], 1, v)
    elif d['kind'] == 'bool':
        inp = ch.addBoolValueInput(d['id'], d['label'], True, '', bool(v))
    else:
        inp = ch.addDropDownCommandInput(d['id'], d['label'], adsk.core.DropDownStyles.TextListDropDownStyle)
        for o in d['options']:
            inp.listItems.add(o, o == v, '')
    if d.get('tip'):
        inp.tooltip = d['tip']
    _inp[d['id']] = inp
    return inp


def create_inputs(inputs, s):
    _inp.clear()
    del _info_ids[:]
    for tab_id, tab_label, groups in TABS:
        tab = inputs.addTabCommandInput(tab_id, tab_label)
        tch = tab.children

        if tab_id == 't_wheel':
            dd = tch.addDropDownCommandInput('preset', 'Predefinição',
                                             adsk.core.DropDownStyles.TextListDropDownStyle)
            dd.listItems.add(PRESET_CUSTOM, True, '')
            for name in PRESETS:
                dd.listItems.add(name, False, '')
            dd.tooltip = 'Carrega um conjunto de valores típico. Depois podes ajustar tudo.'
            _inp['preset'] = dd

        for gi, (g_label, expanded, items) in enumerate(groups):
            grp = tch.addGroupCommandInput('%s_g%d' % (tab_id, gi), g_label)
            grp.isExpanded = expanded
            for d in items:
                _add_param(grp.children, d, s[d['id']])

        if tab_id == 't_out':
            rst = tch.addBoolValueInput('reset', 'Repor valores por defeito', False, '', False)
            _inp['reset'] = rst

        info_id = 'info_' + tab_id
        box = tch.addTextBoxCommandInput(info_id, '', '', 7, True)
        box.isFullWidth = True
        _inp[info_id] = box
        _info_ids.append(info_id)


def read_inputs():
    p = {}
    for k, d in PARAMS.items():
        inp = _inp[k]
        if d['kind'] == 'len':
            p[k] = round(inp.value * 10.0, 4)
        elif d['kind'] == 'int':
            p[k] = int(inp.value)
        elif d['kind'] == 'bool':
            p[k] = bool(inp.value)
        else:
            p[k] = inp.selectedItem.name if inp.selectedItem else d['default']
    return p


def write_inputs(values):
    for k, v in values.items():
        if k not in PARAMS or k not in _inp:
            continue
        d, inp = PARAMS[k], _inp[k]
        if d['kind'] == 'len':
            inp.value = mm(float(v))
        elif d['kind'] == 'int':
            inp.value = max(d['lo'], min(d['hi'], int(v)))
        elif d['kind'] == 'bool':
            inp.value = bool(v)
        else:
            for i in range(inp.listItems.count):
                it = inp.listItems.item(i)
                it.isSelected = (it.name == v)


def update_visibility():
    def show(ids, cond):
        for i in ids:
            if i in _inp:
                _inp[i].isVisible = cond
    try:
        show(['flatD'], _inp['boreType'].selectedItem.name == BORE_TYPES[2])
        st = _inp['rimStyle'].selectedItem.name
        show(['lightN'], st == RIM_STYLES[0])
        show(['lightD'], st == RIM_STYLES[0] and _inp['lightN'].value > 0)
        show(['spokeN', 'spokeW'], st in SPOKE_STYLES)
        show(['spokeSweep'], st == 'Raios inclinados')
        show(['hubW', 'setScrew'], st != 'Flange para motor')
        show(['setScrewSize'], st != 'Flange para motor' and _inp['setScrew'].value)
        show(['hubBoltD', 'hubBoltC'], _inp['hubBoltN'].value > 0)
        show(['keyNeck', 'keyBulb', 'keyDepth'], _inp['keyN'].value > 0)
        show(['radRows', 'radD', 'radDp', 'radStagger'], _inp['radN'].value > 0)
        show(['sideH'], _inp['sideT'].value > 0)
        show(['teethH', 'teethW'], _inp['teethN'].value > 0)
        tt = _inp['treadType'].selectedItem.name
        show(['treadW', 'treadDp'], tt != TREADS[0])
        show(['treadN'], tt in TREAD_AROUND)
        show(['treadCircN'], tt in TREAD_CIRC)
        show(['treadAngle'], tt in TREAD_ANGLED)
        show(['crownDrop'], _inp['profile'].selectedItem.name == PROFILES[1])
        show(['boltN'], not _inp['boltAuto'].value)
        show(['pourD'], _inp['pourSize'].selectedItem.name == POUR_SIZES[0])
        show(['ventSize'], _inp['ventN'].value > 0)
        show(['ventD'], _inp['ventN'].value > 0 and _inp['ventSize'].selectedItem.name == VENT_SIZES[0])
        show(['keyVents'], _inp['keyN'].value > 0)
    except Exception:
        pass


def summary_html(p, errors):
    if errors:
        return ('<p style="color:#c62828"><b>&#9888; Corrige antes de gerar:</b></p>'
                + ''.join('<p style="color:#c62828">&bull; %s</p>' % x for x in errors))
    d = derived(p)
    vol = approx_volume(p, d)
    bp = bolt_plan(p, d)
    fix = []
    if p['keyN'] > 0:
        fix.append('%d rasgos' % p['keyN'])
    if p['radN'] > 0:
        txt = '%d furos radiais (%d x %d, %.1f mm de fundo)' % (
            p['radN'] * p['radRows'], p['radRows'], p['radN'], p['radDp'])
        if p['radStagger'] and p['radRows'] > 1:
            dl = stagger_delta(p)
            txt += (', filas desencontradas %.0f&deg;' % math.degrees(2 * dl) if dl > 0
                    else ', <span style="color:#e65100">sem espaço para desencontrar</span>')
        fix.append(txt)
    if d['sideOn']:
        fix.append('abas laterais')
    if p['teethN'] > 0:
        fix.append('%d dentes' % p['teethN'])
    if p['grooveD'] > 0:
        fix.append('canal')
    fixtxt = ', '.join(fix) if fix else '<span style="color:#e65100">nenhuma! o pneu pode rodar</span>'
    shape = (('arredondado (Ø%.0f no meio, Ø%.0f nas bordas)' % (2 * d['Rt'], 2 * d['Re']))
             if d['moto'] else 'plano')
    pour_note = ('<p>Furos na tampa: %d &times; Ø%g de vazamento%s &nbsp;<span style="color:#5a6875">(máx. Ø%.1f)</span></p>'
                 % (p['pourN'], pour_d(p, d),
                    (' · %d &times; Ø%g respiros' % (p['ventN'], vent_d(p, d))) if p['ventN'] > 0 else '',
                    max(0.0, hole_max(d))))
    return ('<p style="color:#2e7d32"><b>&#10004; Tudo pronto &mdash; carrega em OK para gerar.</b></p>'
            '<p>Silicone: <b>%.1f mm</b> de espessura &nbsp;|&nbsp; volume ~<b>%.0f mL</b> (~%.0f g)</p>'
            '<p>Jante: <b>%s</b> em %s</p>'
            '<p>Pneu: <b>%s</b>, piso <b>%s</b></p>'
            '<p>Fixação do pneu: <b>%s</b></p>%s'
            '<p>Molde: Ø%.0f &times; %.0f mm</p>'
            '<p>Parafusos: <b>%s</b>%s</p>' % (
                d['gap'], vol, vol * SILICONE_DENSITY, rim_desc(p), p['rimMat'],
                shape, p['treadType'].lower(), fixtxt, pour_note,
                2 * d['Rm'], p['width'] + 2 * p['lipH'] + p['baseT'] + p['lidT'],
                bolt_bom(bp), bolt_note(p, bp)))


def rim_desc(p):
    st = p['rimStyle']
    if st in SPOKE_STYLES:
        txt = '%d %s' % (p['spokeN'], st.lower())
    elif st == RIM_STYLES[0]:
        txt = 'disco com %d furos de alívio' % p['lightN'] if p['lightN'] else 'disco cheio'
    elif st == 'Flange para motor':
        txt = 'flange para motor (%d furos Ø%g no círculo Ø%g)' % (p['hubBoltN'], p['hubBoltD'], p['hubBoltC'])
    else:
        txt = st.lower()
    if p['setScrew'] and st != 'Flange para motor':
        txt += ' + parafuso de aperto %s' % p['setScrewSize']
    return txt


def bolt_note(p, bp):
    if not bp['n'] or bp['length'] is None:
        return ''
    if p['nutTrap']:
        txt = 'porca embutida numa caixa de %.1f mm' % bp['pocket']
    else:
        txt = 'mín. %.1f mm; porca e anilha por baixo da base' % bp['lmin']
    return ' &nbsp;<span style="color:#5a6875">(%s)</span>' % txt


def refresh_info():
    """Valida e atualiza as caixas de resumo. Devolve True se os parâmetros forem válidos."""
    try:
        p = read_inputs()
        errs = check(p)
        html = summary_html(p, errs)
        ok = not errs
    except Exception:
        html = ('<p style="color:#c62828"><b>Erro interno:</b></p><pre>%s</pre>'
                % traceback.format_exc().replace('<', '&lt;'))
        ok = False
    for i in _info_ids:
        try:
            if _inp[i].formattedText != html:
                _inp[i].formattedText = html
        except Exception:
            pass
    return ok


_preview_group = None      # gráficos temporários da pré-visualização

# cores da pré-visualização (r, g, b, opacidade)
PREVIEW_COLORS = {
    'Jante': (47, 109, 179, 1.0),
    'Pneu (silicone)': (240, 140, 50, 1.0),
    'mold': (150, 160, 170, 0.30),
    'steel': (120, 125, 130, 1.0),
}


PREVIEW_GROUP_ID = 'RobotWheelMold_preview'


def clear_preview():
    """Apaga TODOS os gráficos de pré-visualização deste add-in.
    Não basta guardar a referência ao último grupo: quando o Fusion desfaz a pré-visualização,
    a referência pode ficar inválida e os gráficos ficavam no ecrã (pisos sobrepostos)."""
    global _preview_group
    _preview_group = None
    try:
        design = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
        if not design:
            return
        groups = design.rootComponent.customGraphicsGroups
        for i in range(groups.count - 1, -1, -1):
            grp = groups.item(i)
            try:
                if grp.id == PREVIEW_GROUP_ID:
                    grp.deleteMe()
            except Exception:
                pass
    except Exception:
        log('clear_preview ERRO:\n' + traceback.format_exc())


def show_preview(design, groups):
    """Mostra os corpos temporários como gráficos (sem criar componentes nem entradas na timeline).
    É muito mais rápido do que criar os corpos a sério a cada alteração."""
    global _preview_group
    clear_preview()
    grp = design.rootComponent.customGraphicsGroups.add()
    grp.id = PREVIEW_GROUP_ID
    _preview_group = grp
    for comp_name, bodies, kind, _export in groups:
        key = 'steel' if kind == 'steel' else ('mold' if kind else comp_name)
        r, gr, b, op = PREVIEW_COLORS.get(key, (180, 180, 180, 1.0))
        col = adsk.core.Color.create(r, gr, b, 255)
        try:
            effect = adsk.fusion.CustomGraphicsBasicMaterialColorEffect.create(
                col, col, adsk.core.Color.create(40, 40, 40, 255), adsk.core.Color.create(0, 0, 0, 255),
                20.0, op)
        except Exception:
            effect = adsk.fusion.CustomGraphicsSolidColorEffect.create(col)
        for tb, _name in bodies:
            cg = grp.addBRepBody(tb)
            cg.color = effect
            try:
                cg.isSelectable = False
            except Exception:
                pass


def run_build(p, final):
    import time
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    if not design:
        raise RuntimeError('Abre um design do Fusion (espaço de trabalho Design) antes de correr o comando.')
    t0 = time.time()
    groups, info = build_bodies(p, preview=not final)
    t1 = time.time()
    if not final:
        show_preview(design, groups)
        log('pre-visualizacao: geometria %.2f s, graficos %.2f s (piso: %s)'
            % (t1 - t0, time.time() - t1, p['treadType']))
        return
    clear_preview()
    title, created = add_to_design(design, p, groups)
    log('gerar: geometria %.2f s, design %.2f s' % (t1 - t0, time.time() - t1))
    save_settings(p)
    msg = 'Roda criada: %s.\n\n' % title
    if info['volume'] > 0:
        v = info['volume']
        msg += ('Volume de silicone: %.1f mL (~%.0f g a %.2f g/cm3).\n'
                'Prepara ~%.0f mL (+20%% para perdas no copo e nos furos).\n\n'
                % (v, v * SILICONE_DENSITY, SILICONE_DENSITY, v * 1.2))
    if p['applyMaterials']:
        try:
            msg += mass_report(p, created)
        except Exception:
            log('massas ERRO:\n' + traceback.format_exc())
    bp = bolt_plan(p, derived(p))
    if bp['n'] > 0:
        msg += ('Parafusos para fechar o molde:\n'
                '  %d x %s x %d mm (cabeça cilíndrica DIN 912 / ISO 4762)\n'
                '  %d porcas %s (DIN 934)%s\n'
                '  %d anilhas %s (DIN 125)\n'
                '  Altura do molde fechado: %.1f mm. %s\n\n'
                % (bp['n'], bp['size'], bp['length'], bp['nuts'], bp['size'],
                   ' - embutidas na base' if p['nutTrap'] else '', bp['washers'], bp['size'],
                   bp['grip'],
                   ('Caixa da porca com %.1f mm de fundo.' % bp['pocket']) if p['nutTrap']
                   else ('Comprimento mínimo: %.1f mm.' % bp['lmin'])))
    msg += ('Montagem: base -> jante no pino -> anel -> tampa -> parafusos.\n'
            'Vaza devagar por um furo de vazamento até o silicone sair pelos respiros.')
    if p['exportStl']:
        dlg = _ui.createFolderDialog()
        dlg.title = 'Pasta para exportar os STL'
        if dlg.showDialog() == adsk.core.DialogResults.DialogOK:
            n = export_stl(design, created, dlg.folder)
            msg += '\n\n%d ficheiros STL exportados para:\n%s' % (n, dlg.folder)
    _ui.messageBox(msg, APP_NAME)


# ---------------------------------------------------------------------------
# Event handlers
# ---------------------------------------------------------------------------
LOG_FILE = os.path.join(HERE, 'log.txt')


def log(msg):
    """Registo de diagnóstico em log.txt (pasta do add-in)."""
    try:
        import datetime
        with open(LOG_FILE, 'a', encoding='utf-8') as f:
            f.write('%s  %s\n' % (datetime.datetime.now().strftime('%H:%M:%S'), msg))
    except Exception:
        pass


class CommandCreatedHandler(adsk.core.CommandCreatedEventHandler):
    def notify(self, args):
        log('commandCreated: inicio')
        try:
            cmd = adsk.core.Command.cast(args.command)
            for step, fn in (('tamanho', lambda: (cmd.setDialogInitialSize(430, 640),
                                                    cmd.setDialogMinimumSize(380, 480))),
                             ('texto OK', lambda: setattr(cmd, 'okButtonText', 'Gerar roda + molde'))):
                try:
                    fn()
                except Exception:
                    log('aviso (%s): %s' % (step, traceback.format_exc()))
            create_inputs(cmd.commandInputs, load_settings())
            log('commandCreated: inputs criados (%d)' % len(_inp))
            update_visibility()
            refresh_info()

            for ev, cls in ((cmd.execute, ExecuteHandler),
                            (cmd.executePreview, PreviewHandler),
                            (cmd.inputChanged, InputChangedHandler),
                            (cmd.validateInputs, ValidateHandler),
                            (cmd.destroy, DestroyHandler)):
                h = cls()
                ev.add(h)
                _handlers.append(h)
            log('commandCreated: fim OK')
        except Exception:
            log('commandCreated ERRO:\n' + traceback.format_exc())
            _ui.messageBox('Erro:\n{}'.format(traceback.format_exc()), APP_NAME)


class DestroyHandler(adsk.core.CommandEventHandler):
    def notify(self, args):
        clear_preview()
        try:
            log('dialogo fechado (motivo: %s)' % args.terminationReason)
        except Exception:
            log('dialogo fechado')


class ExecuteHandler(adsk.core.CommandEventHandler):
    def notify(self, args):
        try:
            p = read_inputs()
            errs = check(p)
            if errs:
                _ui.messageBox('\n'.join(errs), APP_NAME)
                args.executeFailed = True
                return
            run_build(p, final=True)
        except Exception:
            args.executeFailed = True
            log('execute ERRO:\n' + traceback.format_exc())
            _ui.messageBox('Erro:\n{}'.format(traceback.format_exc()), APP_NAME)


class PreviewHandler(adsk.core.CommandEventHandler):
    def notify(self, args):
        try:
            p = read_inputs()
            if not p['preview'] or check(p):
                clear_preview()
                return
            run_build(p, final=False)
        except Exception:
            log('preview ERRO:\n' + traceback.format_exc())
            html = ('<p style="color:#c62828"><b>Erro na pré-visualização:</b></p><pre>%s</pre>'
                    % traceback.format_exc().replace('<', '&lt;'))
            for i in _info_ids:
                try:
                    _inp[i].formattedText = html
                except Exception:
                    pass


class InputChangedHandler(adsk.core.InputChangedEventHandler):
    def notify(self, args):
        global _busy
        if _busy:
            return
        try:
            _busy = True
            changed = args.input
            if changed.id == 'reset':
                write_inputs(DEFAULTS)
                changed.value = False
                _inp['preset'].listItems.item(0).isSelected = True
            elif changed.id == 'treadType':
                name = changed.selectedItem.name if changed.selectedItem else TREADS[0]
                write_inputs(TREAD_PRESETS.get(name, {}))
                if name not in (TREADS[0], 'Ranhuras axiais'):
                    _inp['split'].value = True      # estes padrões precisam do anel em 2 metades
            elif changed.id == 'profile':
                if changed.selectedItem and changed.selectedItem.name == PROFILES[1]:
                    _inp['split'].value = True
            elif changed.id == 'preset':
                name = changed.selectedItem.name if changed.selectedItem else PRESET_CUSTOM
                if name in PRESETS:
                    vals = dict(DEFAULTS)
                    vals.update(PRESETS[name])
                    write_inputs(vals)
            update_visibility()
        except Exception:
            log('inputChanged ERRO:\n' + traceback.format_exc())
        finally:
            _busy = False


class ValidateHandler(adsk.core.ValidateInputsEventHandler):
    def notify(self, args):
        try:
            args.areInputsValid = refresh_info()
        except Exception:
            log('validate ERRO:\n' + traceback.format_exc())


# ---------------------------------------------------------------------------
# Entrada / saída do add-in
# ---------------------------------------------------------------------------
PANELS = [PANEL_ID, 'SolidScriptsAddinsPanel']   # menu Create + painel ADD-INS


def run(context):
    global _app, _ui
    try:
        log('---- run() ----')
        _app = adsk.core.Application.get()
        _ui = _app.userInterface
        for pid in PANELS:
            panel = _ui.allToolbarPanels.itemById(pid)
            old = panel.controls.itemById(CMD_ID) if panel else None
            if old:
                old.deleteMe()
        cmd_def = _ui.commandDefinitions.itemById(CMD_ID)
        if cmd_def:
            cmd_def.deleteMe()
        res = RES_DIR if os.path.exists(os.path.join(RES_DIR, '16x16.png')) else ''
        cmd_def = _ui.commandDefinitions.addButtonDefinition(CMD_ID, CMD_NAME, CMD_TOOLTIP, res)
        h = CommandCreatedHandler()
        cmd_def.commandCreated.add(h)
        _handlers.append(h)
        for pid in PANELS:
            panel = _ui.allToolbarPanels.itemById(pid)
            if panel:
                panel.controls.addCommand(cmd_def)
                log('botao adicionado ao painel %s' % pid)
            else:
                log('painel %s nao encontrado' % pid)
        log('run() OK')
    except Exception:
        log('run ERRO:\n' + traceback.format_exc())
        if _ui:
            _ui.messageBox('Falhou ao iniciar:\n{}'.format(traceback.format_exc()), APP_NAME)


def stop(context):
    try:
        log('stop()')
        for pid in PANELS:
            panel = _ui.allToolbarPanels.itemById(pid)
            ctrl = panel.controls.itemById(CMD_ID) if panel else None
            if ctrl:
                ctrl.deleteMe()
        cmd_def = _ui.commandDefinitions.itemById(CMD_ID)
        if cmd_def:
            cmd_def.deleteMe()
        _handlers.clear()
    except Exception:
        if _ui:
            _ui.messageBox('Falhou ao parar:\n{}'.format(traceback.format_exc()), APP_NAME)
