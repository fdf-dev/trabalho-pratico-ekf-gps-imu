import argparse
import csv
import gzip
import math
from pathlib import Path

EARTH_RADIUS_M = 6_378_137.0
LOCATION_COLUMNS = (
    "seconds_elapsed",
    "x_m",
    "y_m",
    "speed",
    "bearing",
    "horizontalAccuracy",
    "speedAccuracy",
    "bearingAccuracy",
)
IMU_COLUMNS = ("seconds_elapsed", "x", "y", "z")


def first_elapsed(path):
    with path.open(newline="", encoding="utf-8-sig") as source:
        reader = csv.DictReader(source)
        row = next(reader, None)
        if row is None:
            raise ValueError(f"{path.name} está vazio.")
        return float(row["seconds_elapsed"])


def open_csv(path):
    return path.open(newline="", encoding="utf-8-sig")


def write_gzip_csv(path, columns, rows):
    with gzip.open(path, "wt", newline="", encoding="utf-8", compresslevel=9) as output:
        writer = csv.DictWriter(output, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def sanitize_location(source_path, target_path, time_origin):
    with open_csv(source_path) as source:
        reader = csv.DictReader(source)
        required = {"seconds_elapsed", "latitude", "longitude", *LOCATION_COLUMNS[3:]}
        missing = required.difference(reader.fieldnames or ())
        if missing:
            raise ValueError(f"Location.csv sem colunas necessárias: {', '.join(sorted(missing))}")

        first = next(
            (row for row in reader if row["latitude"] and row["longitude"]),
            None,
        )
        if first is None:
            raise ValueError("Location.csv não contém coordenadas GPS válidas.")
        latitude_origin = float(first["latitude"])
        longitude_origin = float(first["longitude"])
        cos_latitude = math.cos(math.radians(latitude_origin))

    def rows():
        with open_csv(source_path) as source:
            for row in csv.DictReader(source):
                if not row["latitude"] or not row["longitude"]:
                    continue
                latitude = float(row["latitude"])
                longitude = float(row["longitude"])
                yield {
                    "seconds_elapsed": f"{float(row['seconds_elapsed']) - time_origin:.6f}",
                    "x_m": f"{math.radians(longitude - longitude_origin) * EARTH_RADIUS_M * cos_latitude:.6f}",
                    "y_m": f"{math.radians(latitude - latitude_origin) * EARTH_RADIUS_M:.6f}",
                    **{column: row[column] for column in LOCATION_COLUMNS[3:]},
                }

    write_gzip_csv(target_path, LOCATION_COLUMNS, rows())


def sanitize_imu(source_path, target_path, time_origin):
    with open_csv(source_path) as source:
        reader = csv.DictReader(source)
        required = set(IMU_COLUMNS)
        missing = required.difference(reader.fieldnames or ())
        if missing:
            raise ValueError(f"{source_path.name} sem colunas necessárias: {', '.join(sorted(missing))}")

    def rows():
        with open_csv(source_path) as source:
            for row in csv.DictReader(source):
                yield {
                    "seconds_elapsed": f"{float(row['seconds_elapsed']) - time_origin:.6f}",
                    "x": f"{float(row['x']):.6f}",
                    "y": f"{float(row['y']):.6f}",
                    "z": f"{float(row['z']):.6f}",
                }

    write_gzip_csv(target_path, IMU_COLUMNS, rows())


def main():
    parser = argparse.ArgumentParser(
        description="Gera CSVs compactados com coordenadas e tempos relativos para publicação."
    )
    parser.add_argument("source", type=Path, help="Pasta com os CSVs exportados do Sensor Logger.")
    parser.add_argument("destination", type=Path, help="Pasta de saída para os CSVs transformados.")
    args = parser.parse_args()

    source_files = {
        name: args.source / f"{name}.csv"
        for name in ("Location", "Gyroscope", "Accelerometer")
    }
    for path in source_files.values():
        if not path.is_file():
            raise FileNotFoundError(f"Arquivo necessário não encontrado: {path}")

    time_origin = min(first_elapsed(path) for path in source_files.values())
    args.destination.mkdir(parents=True, exist_ok=True)
    sanitize_location(source_files["Location"], args.destination / "Location.csv.gz", time_origin)
    sanitize_imu(source_files["Gyroscope"], args.destination / "Gyroscope.csv.gz", time_origin)
    sanitize_imu(source_files["Accelerometer"], args.destination / "Accelerometer.csv.gz", time_origin)


if __name__ == "__main__":
    main()
