# Corte de seção — plano inicial

## Confirmado por Allan

- Implementar corte de seção integrado ao AgroLine, com acionamento físico
  das válvulas pela ESP32.
- Planejar e prosseguir em etapas, preservando contexto e economizando uso de IA.

## Decisões ainda abertas

- Número de seções, larguras, posição da antena em relação à barra e articulação.
- Modelo das válvulas, tensão, corrente, tipo de comando e tempos de abertura/fechamento.
- Uso da ESP32 da antena ou de um controlador separado próximo à barra.
- Interface elétrica de potência, alimentação e comunicação até o implemento.
- Regras para modo manual, parada, marcha a ré, GNSS inválido, comunicação
  interrompida, reinício e atualização de firmware.
- Tolerância aceitável de sobreposição/falha, velocidades de trabalho e
  eventual corte fora do limite do talhão. Não presumir este último requisito.
- Como medir aplicação real: comando enviado, saída acionada e válvula aberta
  são estados diferentes; retorno físico ainda não foi definido.

## Etapas e critérios de saída

| Etapa | Entrega | Para concluir | Classe de modelo |
| --- | --- | --- | --- |
| 1. Levantamento | Hardware, uso e pontos de integração no código | Resolver perguntas que bloqueiam arquitetura; separar fatos e propostas | Integração |
| 2. Contrato e controle | Responsabilidades app/ESP32, mensagens, estados e comportamento em falhas | Descrever perda/retorno do link, comandos antigos, reinício, manual e OTA | Decisão difícil |
| 3. Simulador | Trajetórias, barra e cobertura por seção, sem energizar válvulas | Validar retas, curvas, sobreposição parcial, parada, ré e posição antiga | Decisão difícil na geometria; integração na execução |
| 4. Firmware e app | Implementação incremental do contrato aprovado | Verificar sequência, validade, estado das saídas e ausência de regressão GNSS | Integração; delimitada nos trechos locais |
| 5. Bancada | Acionamento com hardware identificado | Medir atrasos e comportamento elétrico, incluindo desconexão e reinício | Integração, com revisão das falhas |
| 6. Campo | Calibração e teste de cobertura | Medir erro de borda em velocidades e manobras acordadas | Decisão difícil se medições conflitarem |

## Hipóteses para avaliar, ainda não decisões

- O app pode calcular a cobertura e o estado desejado; o firmware pode aplicar
  comandos com validade limitada e impor o comportamento local em falhas.
- A cobertura desenhada hoje precisa ser inspecionada antes de servir como
  fonte do corte; desenho visual não prova aplicação nem precisão suficiente.
- GNSS, Wi-Fi, cálculo e válvulas introduzem atrasos: medir o conjunto antes
  de escolher antecipação e tolerâncias. Avaliar precisão com dados de campo.

## Registro de decisões

Ao decidir, acrescentar apenas: data, decisão, motivo, evidência e impacto.
Ainda não há arquitetura, pinagem, protocolo ou hardware de válvula definidos.
