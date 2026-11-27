/**
 * Copyright (c) 2023, RTE (http://www.rte-france.com)
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 * SPDX-License-Identifier: MPL-2.0
 */
package com.powsybl.mathnative;

import com.powsybl.math.matrix.SparseLUDecomposition;
import com.powsybl.math.matrix.SparseMatrix;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * @author Geoffroy Jamgotchian {@literal <geoffroy.jamgotchian at rte-france.com>}
 */
class MatrixTest {

    protected static final double EPSILON = Math.pow(10, -15);

    @Test
    void test() {
        SparseMatrix m = new SparseMatrix(0, 0, new int[] {}, new int[] {}, new double[] {});
        SparseLUDecomposition lu = new SparseLUDecomposition();

        String id = "test";
        int[] ap = new int[] {0, 2, 5, 9, 10, 12};
        int[] ai = new int[] {0, 1, 0, 2, 4, 1, 2, 3, 4, 2, 1, 4};
        double[] ax = new double[] {2.0, 3.0, 3.0, -1.0, 4.0, 4.0, -3.0, 1.0, 2.0, 2.0, 6.0, 1.0};
        lu.init(id, ap, ai, ax);
        double[] b = new double[] {8, 45, -3, 3, 19};
        lu.solve(id, b, false);
        assertArrayEquals(new double[] {1, 2, 3, 4, 5}, b, EPSILON);
        lu.release(id);
    }

    @Test
    void testUpdateWithZeroPivotInRefactorization() {
        SparseMatrix m = new SparseMatrix(0, 0, new int[] {}, new int[] {}, new double[] {});
        SparseLUDecomposition lu = new SparseLUDecomposition();

        String id = "testUpdateWithZeroPivotInRefactorization";
        int[] ap = new int[] {0, 2, 4};
        int[] ai = new int[] {0, 1, 0, 1};
        // diagonal dominant matrix, so pivots are on the diagonal
        lu.init(id, ap, ai, new double[] {2.0, 1.0, 1.0, 2.0});
        try {
            // same pattern but with a zero diagonal: the matrix is not singular but refactorization with the
            // previous pivot order fails, so a whole factorization has to be done instead
            double[] ax = new double[] {0.0, 1.0, 1.0, 0.0};
            double rgrowth = lu.update(id, ap, ai, ax, 1e-10);
            assertEquals(0.0, rgrowth);
            double[] b = new double[] {3, 5};
            lu.solve(id, b, false);
            assertArrayEquals(new double[] {5, 3}, b, EPSILON);

            // a successful refactorization returns a non zero rgrowth
            rgrowth = lu.update(id, ap, ai, ax, 1e-10);
            assertTrue(rgrowth > 0.0);
            b = new double[] {3, 5};
            lu.solve(id, b, false);
            assertArrayEquals(new double[] {5, 3}, b, EPSILON);
        } finally {
            lu.release(id);
        }
    }
}
