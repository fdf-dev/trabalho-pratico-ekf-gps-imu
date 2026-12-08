import sys, pandas as pd
pasta = sys.argv[1]
for nome in ["Location", "Gyroscope", "Accelerometer"]:
    df = pd.read_csv(f"{pasta}/{nome}.csv")
    dt = df["seconds_elapsed"].diff().median()
    print(f"\n== {nome} ==  linhas: {len(df)}  taxa ≈ {1/dt:.1f} Hz")
    print("colunas:", list(df.columns))
    print(df.describe().loc[["mean", "min", "max"]].round(3).T)