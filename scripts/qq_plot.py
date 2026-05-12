#!/usr/bin/env python3
import os
import argparse
import pandas as pd
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy import stats


def main():
    parser = argparse.ArgumentParser(description="Generate a QQ-plot from a CSV column")
    parser.add_argument("--file", default="data.csv", help="CSV file path")
    parser.add_argument("--column", default="value", help="Column to plot (default: value)")
    parser.add_argument("--output", default="reports/qq_plot.png", help="Output image path")
    parser.add_argument("--title", default=None, help="Plot title")
    args = parser.parse_args()

    df = pd.read_csv(args.file)
    if args.column not in df.columns:
        raise SystemExit(f"Column '{args.column}' not found in {args.file}")

    series = pd.to_numeric(df[args.column], errors="coerce").dropna()
    if series.size == 0:
        raise SystemExit(f"No numeric data found in column '{args.column}'")

    outdir = os.path.dirname(args.output)
    if outdir:
        os.makedirs(outdir, exist_ok=True)

    plt.figure(figsize=(6, 6))
    stats.probplot(series, dist="norm", plot=plt)
    plt.title(args.title or f"QQ plot: {args.column}")
    plt.tight_layout()
    plt.savefig(args.output, dpi=150)
    print(f"Saved QQ-plot to {args.output}")


if __name__ == "__main__":
    main()
