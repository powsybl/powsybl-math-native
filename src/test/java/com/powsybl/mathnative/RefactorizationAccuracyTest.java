/*
 * Copyright (c) 2026, Artelys (https://www.artelys.com)
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 * SPDX-License-Identifier: MPL-2.0
 */
package com.powsybl.mathnative;

import com.powsybl.math.matrix.MatrixException;
import com.powsybl.math.matrix.SparseLUDecomposition;
import com.powsybl.math.matrix.SparseMatrix;
import org.junit.jupiter.api.Test;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;
import java.util.Random;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Accuracy of LU updates that reuse the pivot order of a previous factorization (KLU refactorization).
 *
 * <p>A refactorization keeps the pivot order chosen by the last full factorization, for other values. If a pivot of
 * that order becomes tiny relative to its column, the factors grow and the solves can be inaccurate even though the
 * matrix is well conditioned. A refactorization is certified, used as is and 0 returned, if its multipliers (entries of
 * L) are at most 1e5 in magnitude and max|U| at most 10 times the one of the last full factorization. Otherwise its
 * reciprocal pivot growth is returned, and the refactorization is replaced by a full factorization if it is below the
 * threshold given to the update; else it is flagged: its solutions get one step of iterative refinement, and it is
 * replaced by a full factorization before solving more than 15 right-hand sides at once.
 *
 * <p>The tests tell whether a full factorization is used by comparing the solutions bit by bit with those of a full
 * factorization of the same values, for matrices where it chooses other pivots than the refactorization.
 *
 * @author Michaël Gabay {@literal <michael.gabay at artelys.com>}
 */
class RefactorizationAccuracyTest {

    /**
     * Default reciprocal pivot growth threshold of powsybl-core ({@code SparseLUDecomposition}).
     */
    private static final double RGROWTH_THRESHOLD = 1e-10;

    /**
     * Number of right-hand sides above which a flagged refactorization is replaced by a full factorization (lu.cpp).
     */
    private static final int MAX_REFINED_RIGHT_HAND_SIDES = 15;

    /**
     * Componentwise backward error of a refined solution in the small cases below. One refinement step brings them to
     * the order of the unit roundoff (1.1e-16), like full factorizations; without it, they reach at least 7e-14 for
     * one of the two systems (A x = b or A^T x = b).
     */
    private static final double REFINED_BACKWARD_ERROR = 1e-15;

    private static final String JACOBIANS_RESOURCE = "/ieee14-bus4-loss-jacobians.txt";

    /**
     * Pattern of the full 2x2 matrices below, whose values are given in column order: a00, a10, a01, a11.
     */
    private static final int[] AP2 = new int[] {0, 2, 4};
    private static final int[] AI2 = new int[] {0, 1, 0, 1};

    /**
     * [2 1; 1 2]: diagonally dominant, KLU pivots on the diagonal and max|U| is 1 (rows are scaled by their maximum).
     */
    private static final double[] DIAGONALLY_DOMINANT = new double[] {2.0, 1.0, 1.0, 2.0};

    /**
     * [2e-3 1; 1 1]: KLU pivots on the diagonal (multiplier 500, below 1 / pivot tolerance = 1e3), and max|U| is 499.
     */
    private static final double[] GROWN = new double[] {2e-3, 1.0, 1.0, 1.0};

    private static final double[] B2 = new double[] {1.0, 0.3};

    /**
     * Pattern of the full 3x3 matrices below, values in column order.
     */
    private static final int[] AP3 = new int[] {0, 3, 6, 9};
    private static final int[] AI3 = new int[] {0, 1, 2, 0, 1, 2, 0, 1, 2};

    /**
     * [4 1 1; 1 4 1; 1 1 4]: diagonally dominant, KLU pivots on the diagonal and max|U| is 1.
     */
    private static final double[] DIAGONALLY_DOMINANT3 = new double[] {4.0, 1.0, 1.0, 1.0, 4.0, 1.0, 1.0, 1.0, 4.0};

    private static final double[] B3 = new double[] {1.0, 2.0, 3.0};

    static {
        // the native library is loaded by the SparseMatrix class
        new SparseMatrix(0, 0, new int[] {}, new int[] {}, new double[] {});
    }

    /**
     * [d 2; 1 1], well conditioned for small d. KLU pivots on its off-diagonal entries for d below 2e-3, whereas the
     * refactorization with the diagonal pivots of {@link #DIAGONALLY_DOMINANT} has a multiplier 2 / d, max|U| about
     * 2 / d and a reciprocal pivot growth d / 2.
     */
    private static double[] smallPivot(double d) {
        return new double[] {d, 1.0, 2.0, 1.0};
    }

    /**
     * [d 1; 1 1], refactorized with the diagonal pivots of {@link #GROWN}: multiplier and max|U| about 1 / d, that is a
     * growth of U of 1 / (499 d). KLU pivots on its off-diagonal entries for d below 1e-3.
     */
    private static double[] grownPivot(double d) {
        return new double[] {d, 1.0, 1.0, 1.0};
    }

    /**
     * [d -2 8; 0 1 -4; 2 -9 -2], refactorized with the diagonal pivots of {@link #DIAGONALLY_DOMINANT3}: multipliers
     * about 1.8 / d, but max|U| stays 4.2 (reciprocal pivot growth 0.24). KLU chooses other pivots for the values of d
     * below.
     */
    private static double[] largeMultipliers(double d) {
        return new double[] {d, 0.0, 2.0, -2.0, 1.0, -9.0, 8.0, -4.0, -2.0};
    }

    /**
     * Multipliers 3.0e4 (above KLU's own bound 1e3, below 1e5) and U growth 4.2: certified.
     */
    @Test
    void testRefactorizationWithLargeMultipliersAndBoundedGrowthIsCertified() {
        double[] values = largeMultipliers(6e-5);
        SparseLUDecomposition lu = new SparseLUDecomposition();
        String id = "testRefactorizationWithLargeMultipliersAndBoundedGrowthIsCertified";
        lu.init(id, AP3, AI3, DIAGONALLY_DOMINANT3);
        try {
            assertEquals(0.0, lu.update(id, AP3, AI3, values, RGROWTH_THRESHOLD));
            assertCertified(lu, id, AP3, AI3, values, B3);
        } finally {
            lu.release(id);
        }
    }

    /**
     * Multipliers 3.0e5, above the bound, although U does not grow: flagged, the reciprocal pivot growth is returned,
     * and the solutions are refined (backward error 3.1e-12 without refinement, 5.7e-17 with) with solve and solve2, up
     * to 15 right-hand sides. Above, a full factorization replaces the refactorization.
     */
    @Test
    void testRefactorizationWithMultipliersAboveBoundIsFlagged() {
        double[] values = largeMultipliers(6e-6);
        for (int nrhs : new int[] {0, 1, 2, MAX_REFINED_RIGHT_HAND_SIDES}) {
            SparseLUDecomposition lu = new SparseLUDecomposition();
            String id = "testRefactorizationWithMultipliersAboveBoundIsFlagged";
            lu.init(id, AP3, AI3, DIAGONALLY_DOMINANT3);
            try {
                assertEquals(0.237, lu.update(id, AP3, AI3, values, RGROWTH_THRESHOLD), 1e-3);
                assertRefined(lu, id, AP3, AI3, values, B3, nrhs);
                // still the refactorization after solving up to 15 right-hand sides
                assertRefactorizationUsed(lu, id, AP3, AI3, values, B3);
                assertFullFactorizationForManyRightHandSides(lu, id, AP3, AI3, values, B3);
            } finally {
                lu.release(id);
            }
        }
    }

    /**
     * After [2e-3 1; 1 1] (max|U| 499), the refactorizations of [d 1; 1 1] have a max|U| of about 1 / d: certified with
     * a growth of 4 (d = 5e-4), flagged with a growth of 20 (d = 1e-4, backward errors 7e-14 and 2.3e-13 without
     * refinement).
     */
    @Test
    void testGrowthOfUAboveBoundIsFlagged() {
        SparseLUDecomposition lu = new SparseLUDecomposition();
        String id = "testGrowthOfUAboveBoundIsFlagged";
        lu.init(id, AP2, AI2, GROWN);
        try {
            assertEquals(0.0, lu.update(id, AP2, AI2, grownPivot(5e-4), RGROWTH_THRESHOLD));
            assertCertified(lu, id, AP2, AI2, grownPivot(5e-4), B2);
        } finally {
            lu.release(id);
        }
        lu.init(id, AP2, AI2, GROWN);
        try {
            assertEquals(1e-4, lu.update(id, AP2, AI2, grownPivot(1e-4), RGROWTH_THRESHOLD), 1e-6);
            assertRefined(lu, id, AP2, AI2, grownPivot(1e-4), B2, 0);
            assertFullFactorizationForManyRightHandSides(lu, id, AP2, AI2, grownPivot(1e-4), B2);
        } finally {
            lu.release(id);
        }
    }

    /**
     * The growth of U is measured against the last full factorization, whose pivots are reused, not against the last
     * refactorization; a flagged refactorization stops being flagged at the next update, and a full factorization gives
     * a new reference.
     */
    @Test
    void testReferenceIsLastFullFactorization() {
        SparseLUDecomposition lu = new SparseLUDecomposition();
        String id = "testReferenceIsLastFullFactorization";
        lu.init(id, AP2, AI2, GROWN);
        try {
            // max|U| 2e3, certified against 499
            assertEquals(0.0, lu.update(id, AP2, AI2, grownPivot(5e-4), RGROWTH_THRESHOLD));
            // max|U| 1e4: growth 20 against the full factorization (flagged), 5 against the last refactorization
            assertEquals(1e-4, lu.update(id, AP2, AI2, grownPivot(1e-4), RGROWTH_THRESHOLD), 1e-6);
            // certified again: no longer flagged
            assertEquals(0.0, lu.update(id, AP2, AI2, grownPivot(5e-4), RGROWTH_THRESHOLD));
            assertCertified(lu, id, AP2, AI2, grownPivot(5e-4), B2);
        } finally {
            lu.release(id);
        }
        lu.init(id, AP2, AI2, DIAGONALLY_DOMINANT);
        try {
            // reference max|U| 1, then a full factorization of GROWN, the new reference (499)
            assertEquals(0.0, lu.update(id, AP2, AI2, DIAGONALLY_DOMINANT, RGROWTH_THRESHOLD));
            assertEquals(0.0, lu.update(id, AP2, AI2, GROWN, 0));
            assertEquals(0.0, lu.update(id, AP2, AI2, grownPivot(5e-4), RGROWTH_THRESHOLD));
        } finally {
            lu.release(id);
        }
    }

    /**
     * A flagged refactorization whose reciprocal pivot growth is below the threshold given to the update is replaced by
     * a full factorization; the reciprocal pivot growth is still returned.
     */
    @Test
    void testCollapsedRefactorizationIsReplaced() {
        SparseLUDecomposition lu = new SparseLUDecomposition();
        String id = "testCollapsedRefactorizationIsReplaced";
        lu.init(id, AP2, AI2, DIAGONALLY_DOMINANT);
        try {
            // multiplier 2e12, reciprocal pivot growth 5e-13
            assertEquals(5e-13, lu.update(id, AP2, AI2, smallPivot(1e-12), RGROWTH_THRESHOLD), 1e-15);
            assertFullFactorization(lu, id, AP2, AI2, smallPivot(1e-12), B2);
        } finally {
            lu.release(id);
        }
        // reciprocal pivot growth 5e-10: above the default threshold, flagged; below a threshold of 1e-9, replaced
        lu.init(id, AP2, AI2, DIAGONALLY_DOMINANT);
        try {
            assertEquals(5e-10, lu.update(id, AP2, AI2, smallPivot(1e-9), RGROWTH_THRESHOLD), 1e-12);
            assertRefined(lu, id, AP2, AI2, smallPivot(1e-9), B2, 0);
        } finally {
            lu.release(id);
        }
        lu.init(id, AP2, AI2, DIAGONALLY_DOMINANT);
        try {
            assertEquals(5e-10, lu.update(id, AP2, AI2, smallPivot(1e-9), 1e-9), 1e-12);
            assertFullFactorization(lu, id, AP2, AI2, smallPivot(1e-9), B2);
        } finally {
            lu.release(id);
        }
    }

    /**
     * A pivot of 1e-310 makes the factors of the refactorization infinite and its reciprocal pivot growth 0: replaced by
     * a full factorization.
     */
    @Test
    void testOverflowingRefactorizationIsReplaced() {
        double[] values = new double[] {1e-310, 1.0, 1.0, 1.0, 1.0, 2.0, 1.0, 3.0, 1.0};
        SparseLUDecomposition lu = new SparseLUDecomposition();
        String id = "testOverflowingRefactorizationIsReplaced";
        lu.init(id, AP3, AI3, DIAGONALLY_DOMINANT3);
        try {
            assertEquals(0.0, lu.update(id, AP3, AI3, values, RGROWTH_THRESHOLD));
            assertFullFactorization(lu, id, AP3, AI3, values, B3);
        } finally {
            lu.release(id);
        }
    }

    /**
     * A NaN in the factors is not taken as bounded, even when finite multipliers come after it: the refactorization is
     * not certified, and its reciprocal pivot growth returned instead of 0. Here the first column has the NaN
     * multiplier, and the second column, without entry in the first row, has a finite one.
     */
    @Test
    void testNanMultiplierIsNotCertified() {
        int[] ap = new int[] {0, 3, 5, 8};
        int[] ai = new int[] {0, 1, 2, 1, 2, 0, 1, 2};
        double[] initial = new double[] {4.0, 1.0, 1.0, 4.0, 1.0, 1.0, 1.0, 4.0};
        for (int k : new int[] {1, 2}) {
            double[] values = initial.clone();
            values[k] = Double.NaN;
            SparseLUDecomposition lu = new SparseLUDecomposition();
            String id = "testNanMultiplierIsNotCertified";
            lu.init(id, ap, ai, initial);
            try {
                double rgrowth = lu.update(id, ap, ai, values, RGROWTH_THRESHOLD);
                assertTrue(rgrowth != 0.0, "NaN at " + k + ", rgrowth " + rgrowth);
            } finally {
                lu.release(id);
            }
        }
    }

    /**
     * Without a positive threshold, the update is a full factorization, whatever the values.
     */
    @Test
    void testUpdateWithoutRefactorization() {
        for (double threshold : new double[] {0, -1}) {
            SparseLUDecomposition lu = new SparseLUDecomposition();
            String id = "testUpdateWithoutRefactorization";
            lu.init(id, AP2, AI2, DIAGONALLY_DOMINANT);
            try {
                assertEquals(0.0, lu.update(id, AP2, AI2, smallPivot(1e-9), threshold));
                assertFullFactorization(lu, id, AP2, AI2, smallPivot(1e-9), B2);
            } finally {
                lu.release(id);
            }
        }
    }

    /**
     * A failed refactorization (zero pivot with the previous pivot order) is replaced by a full factorization, also
     * after a flagged one.
     */
    @Test
    void testFailedRefactorizationIsReplaced() {
        double[] zeroPivot = new double[] {0.0, 1.0, 1.0, 1.0};
        SparseLUDecomposition lu = new SparseLUDecomposition();
        String id = "testFailedRefactorizationIsReplaced";
        lu.init(id, AP2, AI2, DIAGONALLY_DOMINANT);
        try {
            assertEquals(5e-10, lu.update(id, AP2, AI2, smallPivot(1e-9), RGROWTH_THRESHOLD), 1e-12);
            assertEquals(0.0, lu.update(id, AP2, AI2, zeroPivot, RGROWTH_THRESHOLD));
            assertFullFactorization(lu, id, AP2, AI2, zeroPivot, B2);
        } finally {
            lu.release(id);
        }
    }

    /**
     * A failed initialization (singular matrix) leaves no factorization: the next update factorizes from scratch.
     */
    @Test
    void testUpdateAfterFailedInit() {
        SparseLUDecomposition lu = new SparseLUDecomposition();
        String id = "testUpdateAfterFailedInit";
        assertThrows(MatrixException.class, () -> lu.init(id, AP2, AI2, new double[] {1.0, 1.0, 1.0, 1.0}));
        try {
            assertEquals(0.0, lu.update(id, AP2, AI2, new double[] {2.0, 1.0, 1.0, 2.0}, RGROWTH_THRESHOLD));
            double[] b = new double[] {3, 3};
            lu.solve(id, b, false);
            assertArrayEquals(new double[] {1, 1}, b, 1e-15);
        } finally {
            lu.release(id);
        }
    }

    /**
     * The matrix of a flagged refactorization is copied with the pattern given to the update, which may have fewer
     * entries than the factorized one: here [d 2; 1 0] after [2 1; 1 2], refactorized with the diagonal pivots
     * (multiplier and growth of U 2 / d: certified for d = 0.5, flagged and refined for d = 0.01).
     */
    @Test
    void testUpdateWithFewerEntries() {
        int[] ap = new int[] {0, 2, 3};
        int[] ai = new int[] {0, 1, 0};
        for (double d : new double[] {0.5, 0.01}) {
            double[] values = new double[] {d, 1.0, 2.0};
            SparseLUDecomposition lu = new SparseLUDecomposition();
            String id = "testUpdateWithFewerEntries";
            lu.init(id, AP2, AI2, DIAGONALLY_DOMINANT);
            try {
                double rgrowth = lu.update(id, ap, ai, values, RGROWTH_THRESHOLD);
                assertEquals(d == 0.5, rgrowth == 0.0, "rgrowth " + rgrowth);
                for (boolean transpose : new boolean[] {false, true}) {
                    double[] x = B2.clone();
                    lu.solve(id, x, transpose);
                    assertTrue(backwardError(ap, ai, values, x, B2, transpose) <= REFINED_BACKWARD_ERROR);
                }
            } finally {
                lu.release(id);
            }
        }
    }

    /**
     * Invalid dimensions are reported by KLU, for a flagged refactorization as for any other.
     */
    @Test
    void testInvalidDimensionsOfFlaggedRefactorization() {
        SparseLUDecomposition lu = new SparseLUDecomposition();
        String id = "testInvalidDimensionsOfFlaggedRefactorization";
        lu.init(id, AP2, AI2, DIAGONALLY_DOMINANT);
        try {
            assertEquals(5e-10, lu.update(id, AP2, AI2, smallPivot(1e-9), RGROWTH_THRESHOLD), 1e-12);
            ByteBuffer buffer = ByteBuffer.allocateDirect(2 * Double.BYTES).order(ByteOrder.LITTLE_ENDIAN);
            MatrixException e = assertThrows(MatrixException.class, () -> lu.solve2(id, 1, 2, buffer, false));
            assertEquals("klu_solve error KLU_INVALID", e.getMessage());
            e = assertThrows(MatrixException.class, () -> lu.solve2(id, 2, -1, buffer, true));
            assertEquals("klu_tsolve error KLU_INVALID", e.getMessage());
        } finally {
            lu.release(id);
        }
    }

    /**
     * Newton-Raphson sequence of the resource file. With the pivot order chosen for ax0, the refactorization of ax1
     * (multipliers 2.4e3, growth of U 4.4) is certified; those of ax2 (multipliers 2.3e5, growth of U 4.2e2, reciprocal
     * pivot growth 2.0e-5) and ax3 (2.8e9, 5.0e6, 1.6e-9) are flagged and their solutions refined: backward errors from
     * 1.1e-12 and 1.3e-10 (transposed system) to 1.4e-16 for ax2, from 2.3e-8 and 3.5e-7 to 1.2e-15 and 1.8e-13 for ax3.
     */
    @Test
    void testRefactorizationsOfIeee14Jacobians() throws IOException {
        Jacobians jacobians = Jacobians.read();
        int[] ap = jacobians.ap();
        int[] ai = jacobians.ai();
        double[] b = IntStream.range(0, jacobians.size()).mapToDouble(i -> 1.0 + i).toArray();
        SparseLUDecomposition lu = new SparseLUDecomposition();
        String id = "testRefactorizationsOfIeee14Jacobians";
        lu.init(id, ap, ai, jacobians.values().get(0));
        try {
            assertEquals(0.0, lu.update(id, ap, ai, jacobians.values().get(1), RGROWTH_THRESHOLD));
            assertCertified(lu, id, ap, ai, jacobians.values().get(1), b);

            assertEquals(2.0e-5, lu.update(id, ap, ai, jacobians.values().get(2), RGROWTH_THRESHOLD), 1e-6);
            assertRefactorizationUsed(lu, id, ap, ai, jacobians.values().get(2), b);
            assertRefined(lu, id, ap, ai, jacobians.values().get(2), b, 0, 1e-15);

            // sensitivity analysis: more right-hand sides than refined at once, solved with a full factorization
            assertEquals(1.6e-9, lu.update(id, ap, ai, jacobians.values().get(3), RGROWTH_THRESHOLD), 1e-10);
            assertRefactorizationUsed(lu, id, ap, ai, jacobians.values().get(3), b);
            assertRefined(lu, id, ap, ai, jacobians.values().get(3), b, 1, 1e-12);
            assertFullFactorizationForManyRightHandSides(lu, id, ap, ai, jacobians.values().get(3), b);
        } finally {
            lu.release(id);
        }
    }

    /**
     * Same sequence with random symmetric permutations (P A P^T), so that KLU chooses other pivot orders: with the
     * default pivot tolerance, a large part of them do not survive the refactorizations. All the backward errors stay
     * below 1e-10 (at most 1.0e-11, after the refinement of flagged refactorizations of ax3 with reciprocal pivot growths
     * about 3e-10).
     */
    @Test
    void testRefactorizationsOfPermutedIeee14Jacobians() throws IOException {
        Jacobians jacobians = Jacobians.read();
        Random random = new Random(0);
        List<String> errors = new ArrayList<>();
        for (int trial = 0; trial < 50; trial++) {
            Jacobians permuted = jacobians.permute(randomPermutation(jacobians.size(), random));
            SparseLUDecomposition lu = new SparseLUDecomposition();
            String id = "testRefactorizationsOfPermutedIeee14Jacobians" + trial;
            lu.init(id, permuted.ap(), permuted.ai(), permuted.values().get(0));
            try {
                for (int k = 1; k < permuted.values().size(); k++) {
                    double rgrowth = lu.update(id, permuted.ap(), permuted.ai(), permuted.values().get(k), RGROWTH_THRESHOLD);
                    double[] b = IntStream.range(0, permuted.size()).mapToDouble(i -> 1.0 + i).toArray();
                    for (boolean transpose : new boolean[] {false, true}) {
                        double[] x = b.clone();
                        lu.solve(id, x, transpose);
                        double omega = backwardError(permuted.ap(), permuted.ai(), permuted.values().get(k), x, b, transpose);
                        // written so that a NaN backward error is reported too
                        if (!(omega <= 1e-10)) {
                            errors.add(String.format(Locale.ROOT, "trial %d, ax%d (rgrowth %.1e, transpose %b): backward error %.1e",
                                    trial, k, rgrowth, transpose, omega));
                        }
                    }
                }
            } finally {
                lu.release(id);
            }
        }
        assertTrue(errors.isEmpty(), errors.size() + " inaccurate updates: " + String.join("; ", errors));
    }

    /**
     * The current decomposition is a refactorization (its solutions are not those of a full factorization of the same
     * values) that is not flagged: it is still used for more than 15 right-hand sides.
     */
    private static void assertCertified(SparseLUDecomposition lu, String id, int[] ap, int[] ai, double[] values, double[] b) {
        for (boolean transpose : new boolean[] {false, true}) {
            double[] xFull = solveWithFullFactorization(ap, ai, values, b, transpose);
            for (double[] x : solve(lu, id, b, MAX_REFINED_RIGHT_HAND_SIDES + 1, transpose)) {
                assertFalse(Arrays.equals(xFull, x), "transpose " + transpose);
            }
        }
    }

    /**
     * The solutions of the current decomposition for nrhs copies of b (see {@link #solve}) are refined: their backward
     * error is at most the given one.
     */
    static void assertRefined(SparseLUDecomposition lu, String id, int[] ap, int[] ai, double[] values, double[] b, int nrhs,
                              double maxBackwardError) {
        for (boolean transpose : new boolean[] {false, true}) {
            for (double[] x : solve(lu, id, b, nrhs, transpose)) {
                double omega = backwardError(ap, ai, values, x, b, transpose);
                // written so that a NaN backward error fails
                assertTrue(omega <= maxBackwardError, "backward error " + omega + ", transpose " + transpose + ", nrhs " + nrhs);
            }
        }
    }

    private static void assertRefined(SparseLUDecomposition lu, String id, int[] ap, int[] ai, double[] values, double[] b, int nrhs) {
        assertRefined(lu, id, ap, ai, values, b, nrhs, REFINED_BACKWARD_ERROR);
    }

    /**
     * The current decomposition is not a full factorization: its solutions are not those of a full factorization of the
     * same values.
     */
    static void assertRefactorizationUsed(SparseLUDecomposition lu, String id, int[] ap, int[] ai, double[] values, double[] b) {
        for (boolean transpose : new boolean[] {false, true}) {
            double[] x = b.clone();
            lu.solve(id, x, transpose);
            assertFalse(Arrays.equals(solveWithFullFactorization(ap, ai, values, b, transpose), x), "transpose " + transpose);
        }
    }

    /**
     * The current decomposition is a flagged refactorization: more than 15 right-hand sides are solved with a full
     * factorization, which is used from then on.
     */
    private static void assertFullFactorizationForManyRightHandSides(SparseLUDecomposition lu, String id, int[] ap, int[] ai, double[] values,
                                                                     double[] b) {
        boolean transpose = true;
        double[] xFull = solveWithFullFactorization(ap, ai, values, b, transpose);
        for (double[] x : solve(lu, id, b, MAX_REFINED_RIGHT_HAND_SIDES + 1, transpose)) {
            assertArrayEquals(xFull, x, 0.0);
        }
        assertFullFactorization(lu, id, ap, ai, values, b);
    }

    /**
     * The solutions of the current decomposition are those of a full factorization.
     */
    static void assertFullFactorization(SparseLUDecomposition lu, String id, int[] ap, int[] ai, double[] values, double[] b) {
        for (boolean transpose : new boolean[] {false, true}) {
            double[] x = b.clone();
            lu.solve(id, x, transpose);
            assertArrayEquals(solveWithFullFactorization(ap, ai, values, b, transpose), x, 0.0, "transpose " + transpose);
        }
    }

    /**
     * Solutions for nrhs copies of b with the current decomposition: with solve if nrhs is 0 (one solution), with
     * solve2 otherwise (column-major direct buffer in the byte order of powsybl-core).
     */
    private static double[][] solve(SparseLUDecomposition lu, String id, double[] b, int nrhs, boolean transpose) {
        int n = b.length;
        if (nrhs == 0) {
            double[] x = b.clone();
            lu.solve(id, x, transpose);
            return new double[][] {x};
        }
        ByteBuffer buffer = ByteBuffer.allocateDirect(n * nrhs * Double.BYTES).order(ByteOrder.LITTLE_ENDIAN);
        for (int c = 0; c < nrhs; c++) {
            for (double bi : b) {
                buffer.putDouble(bi);
            }
        }
        lu.solve2(id, n, nrhs, buffer, transpose);
        double[][] x = new double[nrhs][n];
        for (int c = 0; c < nrhs; c++) {
            for (int i = 0; i < n; i++) {
                x[c][i] = buffer.getDouble((c * n + i) * Double.BYTES);
            }
        }
        return x;
    }

    /**
     * Solution of A x = b (or A^T x = b) with a full factorization of A.
     */
    private static double[] solveWithFullFactorization(int[] ap, int[] ai, double[] ax, double[] b, boolean transpose) {
        SparseLUDecomposition lu = new SparseLUDecomposition();
        String id = "fullFactorization";
        lu.init(id, ap, ai, ax);
        try {
            double[] x = b.clone();
            lu.solve(id, x, transpose);
            return x;
        } finally {
            lu.release(id);
        }
    }

    /**
     * Componentwise (Oettli-Prager) backward error of x as a solution of A x = b (or A^T x = b), A being square and in
     * compressed sparse column format: max_i |b - A x|_i / (|A| |x| + |b|)_i over the rows with a nonzero denominator.
     */
    private static double backwardError(int[] ap, int[] ai, double[] ax, double[] x, double[] b, boolean transpose) {
        int n = ap.length - 1;
        double[] r = b.clone();
        double[] scale = Arrays.stream(b).map(Math::abs).toArray();
        for (int j = 0; j < n; j++) {
            for (int k = ap[j]; k < ap[j + 1]; k++) {
                int row = transpose ? j : ai[k];
                double term = ax[k] * x[transpose ? ai[k] : j];
                r[row] -= term;
                scale[row] += Math.abs(term);
            }
        }
        double omega = 0;
        for (int i = 0; i < n; i++) {
            if (scale[i] != 0) {
                // Math.max propagates a NaN
                omega = Math.max(omega, Math.abs(r[i]) / scale[i]);
            }
        }
        return omega;
    }

    private static int[] randomPermutation(int n, Random random) {
        int[] p = IntStream.range(0, n).toArray();
        for (int i = n - 1; i > 0; i--) {
            int j = random.nextInt(i + 1);
            int tmp = p[i];
            p[i] = p[j];
            p[j] = tmp;
        }
        return p;
    }

    /**
     * Square matrices with the same structure in compressed sparse column format: column start indices ap, row
     * indices ai, and the successive values ax0, ax1...
     */
    record Jacobians(int[] ap, int[] ai, List<double[]> values) {

        int size() {
            return ap.length - 1;
        }

        /**
         * Reads the resource file: each array is a name followed by its values, '#' starts a comment line.
         */
        static Jacobians read() throws IOException {
            Map<String, List<String>> arrays = new HashMap<>();
            try (BufferedReader reader = new BufferedReader(new InputStreamReader(
                    Objects.requireNonNull(RefactorizationAccuracyTest.class.getResourceAsStream(JACOBIANS_RESOURCE)), StandardCharsets.UTF_8))) {
                List<String> current = null;
                String line;
                while ((line = reader.readLine()) != null) {
                    if (line.startsWith("#") || line.isBlank()) {
                        continue;
                    }
                    for (String token : line.trim().split("\\s+")) {
                        if (Character.isLetter(token.charAt(0))) {
                            current = new ArrayList<>();
                            arrays.put(token, current);
                        } else {
                            Objects.requireNonNull(current).add(token);
                        }
                    }
                }
            }
            List<double[]> values = new ArrayList<>();
            for (int k = 0; arrays.containsKey("ax" + k); k++) {
                values.add(arrays.get("ax" + k).stream().mapToDouble(Double::parseDouble).toArray());
            }
            return new Jacobians(arrays.get("ap").stream().mapToInt(Integer::parseInt).toArray(),
                    arrays.get("ai").stream().mapToInt(Integer::parseInt).toArray(),
                    values);
        }

        /**
         * Symmetric permutation B = P A P^T, with B(i, j) = A(p[i], p[j]), row indices sorted within columns.
         */
        Jacobians permute(int[] p) {
            int n = size();
            int[] pinv = new int[n];
            for (int i = 0; i < n; i++) {
                pinv[p[i]] = i;
            }
            int[] bp = new int[n + 1];
            int[] bi = new int[ai.length];
            List<double[]> bx = new ArrayList<>();
            values.forEach(ax -> bx.add(new double[ai.length]));
            for (int j = 0; j < n; j++) {
                // entries of the original column p[j], sorted by row in the permuted matrix
                int[] entries = IntStream.range(ap[p[j]], ap[p[j] + 1]).boxed()
                        .sorted(Comparator.comparingInt(k -> pinv[ai[k]]))
                        .mapToInt(Integer::intValue)
                        .toArray();
                for (int k = 0; k < entries.length; k++) {
                    bi[bp[j] + k] = pinv[ai[entries[k]]];
                    for (int v = 0; v < values.size(); v++) {
                        bx.get(v)[bp[j] + k] = values.get(v)[entries[k]];
                    }
                }
                bp[j + 1] = bp[j] + entries.length;
            }
            return new Jacobians(bp, bi, bx);
        }
    }
}
