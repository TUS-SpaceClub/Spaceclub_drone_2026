"""Plot recorded paths. Defaults to the newest log containing valid armed data."""
import argparse
import math
from pathlib import Path

import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

LOG_DIR = Path(__file__).resolve().parent / 'flight_logs'


def load_flight(path):
    df = pd.read_csv(path)
    required = ('Armed', 'Rel_X_m', 'Rel_Y_m')
    if any(column not in df for column in required):
        raise ValueError('Missing Armed / Rel_X_m / Rel_Y_m columns')
    for column in required:
        df[column] = pd.to_numeric(df[column], errors='coerce')
    # Split before filtering: never draw a line across disarm, stale data or reset.
    valid = df['Armed'].eq(1) & df['Rel_X_m'].notna() & df['Rel_Y_m'].notna()
    valid &= df['Rel_X_m'].map(math.isfinite) & df['Rel_Y_m'].map(math.isfinite)
    for column in ('FC_Fresh', 'Sensors_Ready'):
        if column in df:
            valid &= pd.to_numeric(df[column], errors='coerce').eq(1)
    boundary = valid.ne(valid.shift(fill_value=False))
    for column in ('Flight_ID', 'Run_ID', 'Pattern'):
        if column in df:
            boundary |= df[column].ne(df[column].shift())
    if 'FC_Time_ms' in df:
        delta = pd.to_numeric(df['FC_Time_ms'], errors='coerce').diff()
        boundary |= delta.lt(0) | delta.gt(1500)
    df['_segment'] = boundary.cumsum()
    df = df.loc[valid].copy()
    if df.empty:
        raise ValueError('No valid armed samples')
    return df


def choose_log(path=None, log_dir=LOG_DIR):
    if path:
        return Path(path), load_flight(path)
    for candidate in sorted(Path(log_dir).glob('*.csv'), key=lambda p: p.stat().st_mtime, reverse=True):
        try:
            return candidate, load_flight(candidate)
        except (ValueError, OSError, pd.errors.ParserError):
            continue
    raise ValueError(f'No flight logs with valid armed samples in {log_dir}')


def plot_flight(df, name='', field=False, targets=False):
    fig, ax = plt.subplots(figsize=(9, 8))
    if field:
        ax.add_patch(Rectangle((0, 0), 30, 42, fill=False, color='black'))
        for x in (0, 28):
            ax.add_patch(Rectangle((x, 0), 2, 42, color='gray', alpha=.2))
        for y in (0, 32):
            ax.add_patch(Rectangle((2, y), 26, 10, fill=False, color='gray'))
        ax.add_patch(Circle((15, 21), 7, fill=False, color='green', linestyle='--'))
        ax.add_patch(Rectangle((12.5, 32), 1, 9, fill=False, color='red'))
        ax.set_xlim(-2, 32)
        ax.set_ylim(44, -2)
        ax.set_xlabel('Illustrative field X (m)')
        ax.set_ylabel('Illustrative field Y (m)')
    else:
        ax.set_xlabel('Right of display origin (m)')
        ax.set_ylabel('Forward of display origin (m)')
    def xy(rows, target=False):
        forward = rows['Target_Rel_X_m' if target else 'Rel_X_m']
        right = rows['Target_Rel_Y_m' if target else 'Rel_Y_m']
        return (13 + right, 36.5 - forward) if field else (right, forward)
    labels = set()
    for _, rows in df.groupby('_segment', sort=False):
        pattern = str(rows['Pattern'].iloc[0]) if 'Pattern' in rows else 'Recorded'
        label = pattern if pattern not in labels else None
        labels.add(pattern)
        x, y = xy(rows)
        ax.plot(x, y, '.-', markersize=2, linewidth=1.5, label=label)
        ax.plot(x.iloc[0], y.iloc[0], 'go', markersize=5,
                label='First recorded sample' if 'start' not in labels else None)
        ax.plot(x.iloc[-1], y.iloc[-1], 'ro', markersize=5,
                label='Last recorded sample' if 'end' not in labels else None)
        labels.update(('start', 'end'))
        if targets and {'Target_Rel_X_m', 'Target_Rel_Y_m', 'State'} <= set(rows):
            active = rows[rows['State'].isin(('ENTRY_HOLD', 'CIRCLE', 'VERIFY_RETURN'))]
            if not active.empty:
                tx, ty = xy(active, target=True)
                ax.plot(tx, ty, 'k--', alpha=.4, label='Commanded targets' if 'targets' not in labels else None)
                labels.add('targets')
    ax.set_aspect('equal', adjustable='box')
    ax.grid(True, linestyle=':')
    ax.set_title(f'Flight trajectory: {name}' + ('\nIllustrative field placement' if field else ''))
    ax.legend()
    fig.tight_layout()
    return fig


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', nargs='?')
    parser.add_argument('--log-dir', type=Path, default=LOG_DIR)
    parser.add_argument('--field', action='store_true', help='Use the GUI illustrative field coordinates')
    parser.add_argument('--targets', action='store_true')
    parser.add_argument('--save', type=Path)
    parser.add_argument('--no-show', action='store_true')
    args = parser.parse_args(argv)
    try:
        path, df = choose_log(args.csv, args.log_dir)
    except (ValueError, OSError, pd.errors.ParserError) as error:
        parser.exit(1, f'{error}\n')
    print(f'Reading: {path}')
    fig = plot_flight(df, path.name, args.field, args.targets)
    if args.save:
        fig.savefig(args.save, dpi=160)
    if not args.no_show:
        plt.show()
    plt.close(fig)


if __name__ == '__main__':
    main()
