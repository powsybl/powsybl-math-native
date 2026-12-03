/**
 * Copyright (c) 2023, RTE (http://www.rte-france.com)
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 */
package com.powsybl.mathnative;

import com.powsybl.math.matrix.SparseLUDecomposition;
import com.powsybl.math.matrix.SparseMatrix;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.stream.IntStream;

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

            // a successful refactorization whose factors did not grow is used without computing its rgrowth (see
            // testUpdateComputesRgrowthOfGrownRefactorization for factors that grow)
            rgrowth = lu.update(id, ap, ai, ax, 1e-10);
            assertEquals(0.0, rgrowth);
            b = new double[] {3, 5};
            lu.solve(id, b, false);
            assertArrayEquals(new double[] {5, 3}, b, EPSILON);
        } finally {
            lu.release(id);
        }
    }

    /**
     * Counterpart of the 0 returned above: when the factors of a refactorization do grow, update computes its
     * reciprocal pivot growth (rgrowth), returns it and compares it to the threshold it is given. Real case: the
     * Newton-Raphson Jacobian at convergence of the IEEE 14-bus network after the loss of bus 4 (ax3 of the resource of
     * {@link RefactorizationAccuracyTest}), refactorized with the pivot order chosen for the first Jacobian (ax0), has a
     * reused pivot that became small: multipliers up to 2.8e9 and an rgrowth of about 1.6e-9, although the matrix is
     * well conditioned. The test does not rely on that value: the second threshold is derived from the rgrowth measured
     * with the first one.
     */
    @Test
    void testUpdateComputesRgrowthOfGrownRefactorization() throws IOException {
        RefactorizationAccuracyTest.Jacobians jacobians = RefactorizationAccuracyTest.Jacobians.read();
        int[] ap = jacobians.ap();
        int[] ai = jacobians.ai();
        double[] ax0 = jacobians.values().get(0);
        double[] ax3 = jacobians.values().get(3);
        double[] b = IntStream.range(0, jacobians.size()).mapToDouble(i -> 1.0 + i).toArray();
        SparseLUDecomposition lu = new SparseLUDecomposition();
        String id = "testUpdateComputesRgrowthOfGrownRefactorization";

        // threshold below the rgrowth: the refactorization is kept, its solutions refined
        double threshold = 1e-10; // default of powsybl-core
        double rgrowth;
        lu.init(id, ap, ai, ax0);
        try {
            rgrowth = lu.update(id, ap, ai, ax3, threshold);
            assertTrue(rgrowth > 0, "rgrowth " + rgrowth + " was not computed (0 is returned for certified refactorizations only)");
            assertTrue(rgrowth > threshold, "rgrowth " + rgrowth + " is not above the threshold " + threshold);
            RefactorizationAccuracyTest.assertRefactorizationUsed(lu, id, ap, ai, ax3, b);
            RefactorizationAccuracyTest.assertRefined(lu, id, ap, ai, ax3, b, 0, 1e-12);
        } finally {
            lu.release(id);
        }

        // threshold above the rgrowth just measured: the same refactorization is replaced by a full factorization
        double higherThreshold = 10 * rgrowth;
        lu.init(id, ap, ai, ax0);
        try {
            double rgrowthAbove = lu.update(id, ap, ai, ax3, higherThreshold);
            assertEquals(rgrowth, rgrowthAbove, "same refactorization, same rgrowth");
            assertTrue(rgrowthAbove < higherThreshold, "rgrowth " + rgrowthAbove + " is not below the threshold " + higherThreshold);
            RefactorizationAccuracyTest.assertFullFactorization(lu, id, ap, ai, ax3, b);
        } finally {
            lu.release(id);
        }
    }
}
