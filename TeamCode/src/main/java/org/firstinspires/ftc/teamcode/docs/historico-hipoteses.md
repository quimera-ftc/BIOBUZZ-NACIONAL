# Histórico de hipóteses e alternativas
*Reconstruído em 19/12/2026*

## Caso 1: Agro Não Segura Posição
- **Problema:** O servo taura responsavel pelo funcionamento do intake movel não segurava posição e caía depois de estressar muito a movimentação do robô
- **Alternativas consideradas:** A) Ajustar os parâmetros pelo programador de servo B) Alimentar o servo via Servo Hub (6V)
- **Decisão e justificativa:** escolhemos a alternativa A porque achamos que seria mais fácil pela disponibilidade de material e praticidade

## Caso 2: Torre Sem Mira
- **Problema:** A torre perdia o tracking assim que o código alternava do período autônomo pro período teleoperado
- **Alternativas consideradas:** A) Recalibrar torreta e odometria B) Criação de um botão que recalculava a torre a partir de uma nova posição
- **Decisão e justificativa:** escolhemos a alternativa B porque era mais prático e mais preciso criar um botão em que o follower atualizava sua pose

## Caso 3: Armazenamento de Pose
- **Problema:** A pose do código anterior se perdia e não conseguíamos usar ela em outro opmode
- **Alternativas consideradas:** A) Criar um método de instância que salva a pose do último opmode para podermos usar no próximo B) Usar uma pose fixa, como uma variável constante
- **Decisão e justificativa:** escolhemos a alternativa A porque assim tínhamos certeza que a pose seria armazenada e passada para frente, ao contrário da fixa, onde se houvesse alguma interferência durante o último opmode a pose estaria incorreta

## Caso 4: Brownouts do Robô
- **Problema:** Como o barramento do control hub aguenta apenas 20A por vez, e cada motor usa 8A em seu uso máximo, nosso robô apresentava mal funcionamento quando diversos mecanismos eram utilizados
- **Alternativas consideradas:** A) Criar uma classe que controlava o pico da tensão em nos motores B) Limitar o uso de mecanismos a dois por vez
- **Decisão e justificativa:** escolhemos a alternativa A porque havia momentos onde o robô precisava que todos os mecanismos funcionassem simultaneamente, e com a suavização do pico de tensão, o robô diminuiu significativamente o mal funcionamento
