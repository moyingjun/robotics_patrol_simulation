"""Check exact parity of the fast live footprint test with the P2 reference."""
from random import Random
from unittest import TestCase, main

import numpy as np

from nav_session import Grid, MapInfo, live_sweep, swept
from w266_map_contract import grid_xy_to_map


class FootprintParity(TestCase):
    def test_map_cost_and_unknown(self):
        generator=Random(213)
        for heading in (0,.63,-1.1):
            info=MapInfo(83,64,.05,-1.74,.3,heading)
            static_cells=np.zeros((64,83),dtype=np.int8)
            static_cells[36:43,35:60]=-1
            static_cells[22:30,42:51]=100
            cost_cells=np.zeros_like(static_cells,dtype=np.uint8)
            cost_cells[35:44,34:62]=255
            cost_cells[21:31,41:53]=254
            cost_cells[19,19:29]=253
            static=Grid(info,static_cells,lambda cell:cell!=0)
            cost=Grid(info,cost_cells,lambda cell:cell>=254)

            def point(x,y):
                return grid_xy_to_map(x,y,info)

            def choice():
                return point(generator.uniform(.0,4.15),generator.uniform(0,3.2))

            paths=[[point(.8,.75),point(1.16,.75)], [point(.8,.75),point(1.3,.99)],
                   [point(.10,1)], [point(2.4,1.25)],
                   [point(1.75,1.8),point(3.2,1.9)]]
            paths.extend([choice(),choice()] for _ in range(45))
            actual=[live_sweep(path,static,cost) for path in paths]
            self.assertIn(True,actual)
            self.assertIn(False,actual)
            self.assertEqual(actual,[swept(path,static,cost) for path in paths])


if __name__=="__main__":
    main()
