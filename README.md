# Fusão GPS/IMU com EKF para Localização Veicular

Projeto em Python para estimar a trajetória de um veículo pela fusão de medidas de GPS, giroscópio e acelerômetro usando um Filtro de Kalman Estendido (EKF).

## Objetivos

- Simular uma trajetória e comparar GPS, navegação inercial e EKF.
- Avaliar a perda temporária de GPS e calcular métricas de erro.
- Oferecer um caminho de processamento para arquivos exportados pelo aplicativo Sensor Logger.

## Executar a simulação

Na pasta do projeto, instale `numpy` e `matplotlib` e execute:

```bash
python main.py --synthetic
```

Para simular uma interrupção do GPS entre 40 s e 70 s:

```bash
python main.py --synthetic --dropout 40 70
```

## Executar com os dados desidentificados

Instale também `pandas` e execute:

```bash
python main.py --data dados_publicos
python ekf.py dados_publicos --noshow
```

Os scripts leem `Location.csv`, `Gyroscope.csv` e `Accelerometer.csv`, inclusive no formato gzipado `.csv.gz`.

## Arquivos

- `main.py` e `ekf.py`: implementações do EKF e experimentos.
- `anonymize_sensor_logger.py`: gera cópias desidentificadas a partir de uma exportação local do Sensor Logger.
- `dados_publicos/Location.csv.gz`, `Gyroscope.csv.gz` e `Accelerometer.csv.gz`: entradas reduzidas para o EKF.
- `inspecionar.py`: resumo dos dados do Sensor Logger.
- `resultado_real.png`, `resultado_dropout.png` e `metricas_dropout.csv`: resultados já gerados.

## Dados e privacidade

Os dados publicados foram desidentificados por segurança: as coordenadas GPS absolutas foram convertidas em `x_m`/`y_m` relativas ao primeiro ponto, os tempos absolutos foram removidos e `seconds_elapsed` foi reiniciado. Foram incluídos somente localização, giroscópio e acelerômetro; metadados, rede/Wi-Fi e demais sensores não foram publicados. A geometria da trajetória permanece, portanto a transformação reduz a exposição, mas não garante anonimato. Os CSVs originais continuam fora do repositório. Para gerar novamente as cópias públicas a partir de uma exportação local:

```bash
python anonymize_sensor_logger.py dados dados_publicos
```

Não foi definida uma licença de redistribuição para este repositório.# Fusão GPS/IMU com EKF para Localização Veicular

Projeto em Python para estimar a trajetória de um veículo pela fusão de medidas de GPS, giroscópio e acelerômetro usando um Filtro de Kalman Estendido (EKF).

## Objetivos

- Simular uma trajetória e comparar GPS, navegação inercial e EKF.
- Avaliar a perda temporária de GPS e calcular métricas de erro.
- Oferecer um caminho de processamento para arquivos exportados pelo aplicativo Sensor Logger, quando os dados forem disponibilizados localmente.

## Executar a simulação

Na pasta do projeto, instale `numpy` e `matplotlib` e execute:

```bash
python main.py --synthetic
```

Para simular uma interrupção do GPS entre 40 s e 70 s:

```bash
python main.py --synthetic --dropout 40 70
```

`ekf.py` contém uma implementação adicional voltada a dados do Sensor Logger; esse caminho requer também `pandas`. Os CSVs exportados do Sensor Logger não estão neste repositório. Para usar dados locais, siga os nomes de arquivos e colunas esperados pelo script.

## Arquivos

- `main.py` e `ekf.py`: implementações do EKF e experimentos.
- `inspecionar.py`: resumo dos dados do Sensor Logger.
- `resultado_real.png`, `resultado_dropout.png` e `metricas_dropout.csv`: resultados já gerados.

## Dados e privacidade

Os CSVs exportados do Sensor Logger não estão incluídos nesta publicação. Os arquivos locais contêm campos de GPS (`latitude` e `longitude`), timestamps e identificadores de dispositivo e rede; revise e remova essas informações antes de publicar qualquer cópia. Para reproduzir os exemplos sem os registros locais, execute `main.py --synthetic`.

Não foi definida uma licença de redistribuição para este repositório.# Fusão GPS/IMU com EKF para Localização Veicular

Projeto em Python para estimar a trajetória de um veículo pela fusão de medidas de GPS, giroscópio e acelerômetro usando um Filtro de Kalman Estendido (EKF).

## Objetivos

- Simular uma trajetória e comparar GPS, navegação inercial e EKF.
- Avaliar a perda temporária de GPS e calcular métricas de erro.
- Oferecer um caminho de processamento para arquivos exportados pelo aplicativo Sensor Logger, quando os dados forem disponibilizados localmente.

## Executar a simulação

Na pasta do projeto, instale `numpy` e `matplotlib` e execute:

```bash
python main.py --synthetic
```

Para simular uma interrupção do GPS entre 40 s e 70 s:

```bash
python main.py --synthetic --dropout 40 70
```

`ekf.py` contém uma implementação adicional voltada a dados do Sensor Logger; esse caminho requer também `pandas`. Os CSVs reais não estão neste repositório. Para usar dados próprios, mantenha-os localmente e siga os nomes de arquivos e colunas esperados pelo script.

## Arquivos

- `main.py` e `ekf.py`: implementações do EKF e experimentos.
- `inspecionar.py`: resumo dos dados do Sensor Logger.
- `resultado_real.png`, `resultado_dropout.png` e `metricas_dropout.csv`: resultados já gerados.

## Dados e privacidade

O teste com dados reais corresponde a uma única trajetória, realizada uma vez para fins de teste; não representa um trajeto constante ou recorrente. Os CSVs originais do Sensor Logger não foram incluídos neste repositório público porque contêm registros de localização e sensores. Para compartilhar uma versão dos dados, remova ou transforme coordenadas e outros identificadores que possam revelar a localização antes da publicação.

Não foi definida uma licença de redistribuição para este repositório.# Fusão GPS/IMU com EKF para Localização Veicular

Projeto em Python para estimar a trajetória de um veículo pela fusão de medidas de GPS, giroscópio e acelerômetro usando um Filtro de Kalman Estendido (EKF).

## Objetivos

- Simular uma trajetória e comparar GPS, navegação inercial e EKF.
- Avaliar a perda temporária de GPS e calcular métricas de erro.
- Oferecer um caminho de processamento para arquivos exportados pelo aplicativo Sensor Logger, quando os dados forem disponibilizados localmente.

## Executar a simulação

Na pasta do projeto, instale `numpy` e `matplotlib` e execute:

```bash
python main.py --synthetic
```

Para simular uma interrupção do GPS entre 40 s e 70 s:

```bash
python main.py --synthetic --dropout 40 70
```

`ekf.py` contém uma implementação adicional voltada a dados do Sensor Logger; esse caminho requer também `pandas`. Os CSVs reais não estão neste repositório. Para usar dados próprios, mantenha-os localmente e siga os nomes de arquivos e colunas esperados pelo script.

## Arquivos

- `main.py` e `ekf.py`: implementações do EKF e experimentos.
- `inspecionar.py`: resumo dos dados do Sensor Logger.
- `resultado_real.png`, `resultado_dropout.png` e `metricas_dropout.csv`: resultados já gerados.

## Dados e privacidade

Os CSVs originais do Sensor Logger foram omitidos desta publicação por conterem registros reais de sensores e localização. Não adicione esses arquivos a um repositório público sem revisar cuidadosamente os dados e obter autorização de todas as pessoas afetadas.

Não foi definida uma licença de redistribuição para este repositório.
