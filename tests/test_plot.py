import os
os.environ['MPLBACKEND'] = 'Agg'
import tempfile
from pathlib import Path
import unittest
import pandas as pd
from plot_trajectory import choose_log, load_flight, plot_flight


class PlotTests(unittest.TestCase):
    def test_skip_empty_latest_and_split_flights(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            flight = root/'flight.csv'
            pd.DataFrame({'Armed':[1,1,0,1,1,1], 'Rel_X_m':[0,1,0,0,1,2],
                          'Rel_Y_m':[0,1,0,0,1,2], 'FC_Fresh':[1,1,1,1,0,1]}).to_csv(flight,index=False)
            empty = root/'empty.csv'
            empty.write_text('Armed,Rel_X_m,Rel_Y_m\n')
            os.utime(empty, (flight.stat().st_mtime+10,)*2)
            selected, data = choose_log(log_dir=root)
            self.assertEqual(selected, flight)
            self.assertEqual(len(data), 4)
            self.assertEqual(data['_segment'].nunique(), 3)
            fig = plot_flight(data, 'test')
            fig.savefig(root/'plot.png')
            self.assertGreater((root/'plot.png').stat().st_size, 1000)

    def test_missing_columns(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'bad.csv'
            path.write_text('x,y\n1,2\n')
            with self.assertRaises(ValueError):
                load_flight(path)


if __name__ == '__main__':
    unittest.main()
