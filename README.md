# Roda + Molde (robô de combate)

Gerador paramétrico de rodas para robôs de combate com **pneu em silicone vazado**:
a jante (impressa em 3D ou maquinada) e o **molde de 4 peças** para vazar o pneu à volta dela.

Duas formas de usar:

| | |
|---|---|
| **Add-in do Autodesk Fusion** (`RobotWheelMold.py`) | Cria tudo dentro do Fusion: componentes, materiais, parafusos, massas e exportação STL. |
| **Versão web** (`web/index.html`) | Corre no navegador, sem instalar nada: parâmetros, visualizador 3D com corte e vista explodida, e descarga de um `.zip` com os STL. |

## O que gera

- **Jante:** 5 tipos (disco com furos de alívio, disco cheio, raios retos, raios inclinados, flange para motor). Furo do eixo redondo, hexagonal ou em D, furos de fixação, parafuso de aperto (grub screw) e material (alumínio, aço, titânio, PLA, PETG, …).
- **Fixação do pneu à jante:** rasgos em fechadura que atravessam o aro, furos radiais cegos na parede do aro (em filas, alinhadas ou desencontradas), abas laterais, dentes e canal.
- **Pneu:** perfil plano ou arredondado (estilo mota), chanfro nas bordas e 6 padrões de piso (liso, axial, diagonal, em V, circunferencial, blocos).
- **Molde:** base com ressalto de centragem e pino com a forma do eixo, anel inteiro ou em 2 metades, tampa com funis de vazamento e respiros (incluindo um por cima de cada rasgo), parafusos de fecho com comprimento comercial calculado e porca opcionalmente embutida.
- **Molde duplo** (versão web): 2 rodas empilhadas que partilham os parafusos. A pilha é base, anel de baixo, separador maciço, anel de cima e tampa. É simétrico: a roda de baixo vai virada e a base tem funis e respiros como a tampa. Vaza-se a de cima pela tampa, deixa-se curar, vira-se o molde e vaza-se a de baixo pela base.
- **Contas:** volume de silicone, massa da jante e da roda completa, filamento do molde e lista de material (parafusos DIN 912, porcas DIN 934, anilhas DIN 125).

## Add-in do Fusion

1. Copia esta pasta para `%APPDATA%\Autodesk\Autodesk Fusion 360\API\AddIns\RobotWheelMold` (Windows) ou `~/Library/Application Support/Autodesk/Autodesk Fusion 360/API/AddIns/RobotWheelMold` (macOS).
2. No Fusion: **Utilities → Add-Ins → Scripts and Add-Ins**, separador **Add-Ins**, escolhe `RobotWheelMold` e **Run**. Opcional: ativa *Run on Startup*.
3. O comando aparece em **Solid → Create → Roda + Molde (Robô)** e no painel **ADD-INS**.

Funciona em documentos *Part* (todas as peças como corpos) e *Assembly* (um componente por peça).
O ficheiro `log.txt`, criado ao lado do add-in, regista cada passo e os tempos, para diagnóstico.

## Versão web

**Usa online:** https://dvdduarte.github.io/robot-wheel-mold/web/

Tem dois modos:
- **Assistente:** 7 passos com desenhos e dicas de como medir (eixo com paquímetro, furação da flange, tamanho da roda). Calcula sozinho os valores técnicos (cubo, aro, rasgos, furos, molde, parafusos).
- **Manual:** todos os parâmetros, com erros que dizem que valores usar e levam diretamente ao campo.

Também podes abrir `web/index.html` num navegador moderno. Precisa de internet para carregar o three.js e a JSCAD a partir de CDN.
Os parâmetros usam as mesmas chaves do add-in. O botão **Parâmetros para o add-in (.json)** gera um
`last_settings.json` que podes pôr na pasta do add-in para o Fusion abrir com os mesmos valores.

## Integrar noutro site (ex.: site da liga)

Tudo corre no navegador de quem visita: não há servidor, contas nem limites. Documentação com exemplos ao vivo:
**https://dvdduarte.github.io/robot-wheel-mold/web/integracao.html**

**1. Componente**: duas linhas de HTML.

```html
<script src="https://dvdduarte.github.io/robot-wheel-mold/web/embed.js"></script>
<robot-wheel-mold preset="beetle" ui="full" height="720"></robot-wheel-mold>
```

Qualquer parâmetro vai como atributo (`tire-d="70"`, `bore-type="Hexagonal"`) ou em `params='{"tireD":70}'`.
O componente tem os métodos `setParams()`, `getState()`, `setView()` e `download('zip' | 'hubTest' | 'json')`, e emite os eventos `rwm-change`, `rwm-built` e `rwm-exported`.

**2. iframe**: `web/index.html?preset=beetle&tireD=64&ui=compact`. Aceita as mensagens `postMessage` `setParams`, `getState`, `setView` e `download`.

**3. Biblioteca JS** (`web/rwm-core.js`): `RobotWheelMold.validate(p)`, `summary(p)`, `build(p)`, `exportZip(p)`, `exportHubTest(p)` e `schema()`.

## Teste de encaixe do cubo

Antes de imprimir ou maquinar a jante, imprime só o cubo, com o furo do eixo e o parafuso de aperto, e experimenta-o no motor.
Na versão web é o botão **STL de teste do cubo**; no add-in é a peça **Teste de encaixe (cubo)**, que entra na exportação STL.
Se ficar apertado, aumenta a **Folga no furo**.

## Materiais recomendados

- **Molde:** PLA (3 perímetros, 20% de enchimento). Usa desmoldante no molde, nunca na jante.
- **Jante:** PETG, PLA+ ou nylon para imprimir; alumínio 6061/7075 para maquinar.
- **Silicone:** silicone de moldagem 1:1 de dureza Shore 20–30A. Faz primeiro um teste de cura sobre uma peça impressa com o mesmo filamento.

## Documentação

`docs/guia-manual.html` explica como modelar a mesma roda à mão, só com as ferramentas do Fusion
([ver online](https://dvdduarte.github.io/robot-wheel-mold/docs/guia-manual.html)).

## Licença

MIT. Ver [LICENSE](LICENSE).
