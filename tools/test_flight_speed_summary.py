"""Check speed units and elapsed-time weighting rather than row weighting."""
import csv
from pathlib import Path
import tempfile

import numpy as np

from tools.flight_speed_summary import TAGS, summarize


def main():
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory)/'flight.csv'
        # 1 m/s for one second followed by 5 m/s for three seconds.
        data = np.zeros((4, len(TAGS)))
        data[:, 0] = [0, 1000000, 2000000, 4000000]
        data[:, 1] = [100, 500, 500, 500]
        data[:, 4] = 37
        data[:, 8:12] = 1600
        data[:, 12] = 1600
        names = ['time (us)', *TAGS[1:]]
        with path.open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(names)
            writer.writerows(data)
        result = summarize(path, .5, 3.5)
        assert result['duration_s'] == 3.
        assert result['horizontal_mps']['min'] == 1.
        assert result['horizontal_mps']['p50'] == 5.
        assert result['horizontal_mps']['max'] == 5.
        assert abs(sum(b['fraction'] for b in result['horizontal_speed_bins'])-1.) < 1e-12
        assert result['horizontal_speed_bins'][2]['seconds'] == .5
        assert result['horizontal_speed_bins'][-1]['seconds'] == 2.5
        assert result['position_trusted_flag_time_fraction'] == 1.
        try:
            summarize(path, 5., 6.)
        except ValueError:
            pass
        else:
            raise AssertionError('must reject invalid analysis window')
    print('PASS: cm/s conversion, clipped time weights, empirical quantiles, speed-bin durations, invalid-window rejection')


if __name__ == '__main__':
    main()
