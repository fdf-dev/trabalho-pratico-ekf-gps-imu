# Fusão GPS/IMU com EKF para Localização Veicular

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
