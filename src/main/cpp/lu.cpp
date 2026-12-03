/**
 * Copyright (c) 2017, RTE (http://www.rte-france.com)
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 *
 * @file lu.cpp
 * @author Geoffroy Jamgotchian <geoffroy.jamgotchian at rte-france.com>
 */

#include <algorithm>
#include <cmath>
#include <string>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>
#include <klu.h>
#include <cs.h>
#include "jniwrapper.hpp"
#include "lu.hpp"
// internal KLU header, for the storage of the factors (GET_POINTER) read by maxFactors; included last because it
// defines short macros (Int, Entry, MAX...)
extern "C" {
#include <klu_internal.h>
}

namespace powsybl {

namespace jni {

jclass ComPowsyblMathMatrixSparseMatrix::_cls = nullptr;
jmethodID ComPowsyblMathMatrixSparseMatrix::_constructor = nullptr;

void ComPowsyblMathMatrixSparseMatrix::init(JNIEnv* env) {
    jclass localCls = env->FindClass("com/powsybl/math/matrix/SparseMatrix");
    _cls = reinterpret_cast<jclass>(env->NewGlobalRef(localCls));
    _constructor = env->GetMethodID(_cls, "<init>", "(II[I[I[D)V");
}

ComPowsyblMathMatrixSparseMatrix::ComPowsyblMathMatrixSparseMatrix(JNIEnv* env, int m, int n, const IntArray& ap, const IntArray& ai, const DoubleArray& ax) :
    JniWrapper<jobject>(env, env->NewObject(_cls, _constructor, m, n, ap.obj(), ai.obj(), ax.obj())) {
}

}  // namespace jni

}  // namespace powsybl

// Problem: a refactorization (klu_refactor) reuses the pivot order of the last full factorization (klu_factor) for new
// values, and nothing then bounds the growth of the factors. The backward error of a solve is bounded by a small
// multiple of the unit roundoff times |L||U| (Higham, Accuracy and Stability of Numerical Algorithms, theorems 9.3 and
// 9.4): a reused pivot that became tiny makes it arbitrarily large while the matrix stays well conditioned. The
// reciprocal pivot growth (rgrowth) that KLU computes, compared to the absolute threshold given to update, only
// catches the collapses: refactorizations with an rgrowth just above it (1e-10 by default) were observed to lose many
// digits in their solves.
//
// Guard: after each refactorization, the largest multiplier (entry of L) and the largest entry of U are read from the
// factors, which is cheap compared to computing rgrowth. The refactorization is certified, and used as is, if its
// factors are about as small as those of a full factorization (constants below). Otherwise rgrowth is computed, and
// the refactorization is:
//   - replaced by a full factorization if rgrowth is below the threshold given to update (this is the previous
//     behavior of the threshold, now applied to the refactorizations that are not certified only);
//   - else flagged: its solutions get one step of iterative refinement, which makes them componentwise backward stable
//     when the factorization is not too unstable (Skeel 1980; Higham, theorems 12.3 and 12.4), and it is replaced by a
//     full factorization before solving many right-hand sides at once (sensitivity analyses).
// Factorizations that are not flagged are solved exactly as before.
//
// The constants below come from a replay of Open Load Flow Jacobians (RTE 1888 and 6515-bus networks, a real grid, IEEE
// cases: 714 refactorizations), where this guard keeps the componentwise backward errors below 6.4e-7 (fresh
// factorizations: 5.1e-7). They may need tuning.

// klu_factor accepts a pivot if its multipliers (entries of L, rows being scaled) are at most 1 / tol = 1e3 in magnitude,
// tol being the pivot tolerance (1e-3 by default). Two more digits are allowed for a certified refactorization.
const double MAX_CERTIFIED_MULTIPLIER = 1e5;

// Largest growth of max|U| of a certified refactorization relative to the last full factorization, whose pivot order it
// reuses: large multipliers are harmless as long as they do not make U grow.
const double MAX_CERTIFIED_U_GROWTH = 10;

// Refining costs about a solve and a residual computation per right-hand side, whereas a full factorization costs about
// 15 of them on the Jacobians of the RTE 6515-bus network (5.3 ms against 0.2 + 0.08 ms): above this number of
// right-hand sides in one call (sensitivity analyses), a flagged refactorization is replaced by a full factorization.
const int MAX_REFINED_RIGHT_HAND_SIDES = 15;

// Square matrix in compressed sparse column format.
struct CscMatrix {
    std::vector<int> ap;
    std::vector<int> ai;
    std::vector<double> ax;
};

// r -= op(A) x, with op(A) = A, or A^T if transpose.
static void subtractProduct(const CscMatrix& a, const double* x, double* r, bool transpose) {
    const std::size_t n = a.ap.size() - 1;
    for (std::size_t j = 0; j < n; j++) {
        for (int k = a.ap[j]; k < a.ap[j + 1]; k++) {
            if (transpose) {
                r[j] -= a.ax[k] * x[a.ai[k]];
            } else {
                r[a.ai[k]] -= a.ax[k] * x[j];
            }
        }
    }
}

// max = max(max, |value|), a NaN being kept once found, so that a NaN in the factors is never taken as bounded.
static void updateMax(double& max, double value) {
    const double magnitude = std::fabs(value);
    if (magnitude > max || std::isnan(magnitude)) {
        max = magnitude;
    }
}

class LUContext {
public:
    LUContext() = default;

    LUContext(const LUContext&) = delete;

    ~LUContext() = default;

    LUContext& operator=(const LUContext&) = delete;

    std::string error() const;

public:
    klu_symbolic* symbolic;
    klu_numeric* numeric;
    klu_common common;

    // max|U| of the last full factorization, negative until computed (at the first refactorization reusing its pivots)
    double refMaxU = -1;

    // copy of the matrix of a flagged refactorization, for the residuals of the refinement and for the full
    // factorization that replaces it before solving many right-hand sides; empty otherwise
    CscMatrix flaggedMatrix;
};

std::string LUContext::error() const {
    switch (common.status) {
        case KLU_OK: return "KLU_OK";
        case KLU_SINGULAR: return "KLU_SINGULAR";
        case KLU_OUT_OF_MEMORY: return "KLU_OUT_OF_MEMORY";
        case KLU_INVALID: return "KLU_INVALID";
        case KLU_TOO_LARGE: return "KLU_TOO_LARGE";
        default: throw std::runtime_error("Unknown KLU status");
    }
}

// Full numeric factorization, replacing the current one.
static void factor(LUContext& context, int* ap, int* ai, double* ax) {
    if (klu_free_numeric(&context.numeric, &context.common) == 0) {
        throw std::runtime_error("klu_free_numeric error " + context.error());
    }
    context.refMaxU = -1;
    context.flaggedMatrix = CscMatrix();
    context.numeric = klu_factor(ap, ai, ax, context.symbolic, &context.common);
    if (!context.numeric) {
        throw std::runtime_error("klu_factor error " + context.error());
    }
}

// Largest magnitudes of the entries of L (unit lower triangular: the multipliers) and of U, NaN if there is a NaN. KLU
// only factorizes the diagonal blocks of the block triangular form; blocks of size 1 are their own pivot, without
// multiplier nor growth, and are skipped.
static void maxFactors(const LUContext& context, double& maxL, double& maxU) {
    maxL = 0;
    maxU = 0;
    const klu_symbolic* symbolic = context.symbolic;
    const klu_numeric* numeric = context.numeric;
    const double* udiag = static_cast<double*>(numeric->Udiag);
    for (int block = 0; block < symbolic->nblocks; block++) {
        const int k1 = symbolic->R[block];
        const int blockSize = symbolic->R[block + 1] - k1;
        if (blockSize == 1) {
            continue;
        }
        Unit* lu = static_cast<Unit*>(numeric->LUbx[block]);
        int* lip = numeric->Lip + k1;
        int* llen = numeric->Llen + k1;
        int* uip = numeric->Uip + k1;
        int* ulen = numeric->Ulen + k1;
        for (int j = 0; j < blockSize; j++) {
            int* indices;
            double* values;
            int length;
            GET_POINTER(lu, lip, llen, indices, values, j, length);
            for (int k = 0; k < length; k++) {
                updateMax(maxL, values[k]);
            }
            GET_POINTER(lu, uip, ulen, indices, values, j, length);
            (void) indices;
            for (int k = 0; k < length; k++) {
                updateMax(maxU, values[k]);
            }
            updateMax(maxU, udiag[k1 + j]);
        }
    }
}

static void kluSolve(LUContext& context, double* b, int ldim, int nrhs, bool transpose) {
    if (transpose) {
        if (klu_tsolve(context.symbolic, context.numeric, ldim, nrhs, b, &context.common) == 0) {
            throw std::runtime_error("klu_tsolve error " + context.error());
        }
    } else {
        if (klu_solve(context.symbolic, context.numeric, ldim, nrhs, b, &context.common) == 0) {
            throw std::runtime_error("klu_solve error " + context.error());
        }
    }
}

// Solves for nrhs right-hand sides stored by column with the leading dimension ldim, overwritten by the solutions.
static void solve(LUContext& context, double* b, int ldim, int nrhs, bool transpose) {
    if (context.flaggedMatrix.ap.empty() || nrhs <= 0 || ldim < context.symbolic->n) {
        // nothing to refine, or invalid dimensions, which KLU reports
        kluSolve(context, b, ldim, nrhs, transpose);
        return;
    }
    if (nrhs > MAX_REFINED_RIGHT_HAND_SIDES) {
        CscMatrix a = std::move(context.flaggedMatrix);
        factor(context, a.ap.data(), a.ai.data(), a.ax.data());
        kluSolve(context, b, ldim, nrhs, transpose);
        return;
    }
    // one step of iterative refinement for all the right-hand sides at once: r = b - op(A) x, op(A) d = r, x += d
    const int n = context.symbolic->n;
    std::vector<double> r(static_cast<std::size_t>(n) * nrhs);
    for (int c = 0; c < nrhs; c++) {
        std::copy(b + static_cast<std::size_t>(c) * ldim, b + static_cast<std::size_t>(c) * ldim + n, r.begin() + static_cast<std::size_t>(c) * n);
    }
    kluSolve(context, b, ldim, nrhs, transpose);
    for (int c = 0; c < nrhs; c++) {
        subtractProduct(context.flaggedMatrix, b + static_cast<std::size_t>(c) * ldim, r.data() + static_cast<std::size_t>(c) * n, transpose);
    }
    kluSolve(context, r.data(), n, nrhs, transpose);
    for (int c = 0; c < nrhs; c++) {
        for (int i = 0; i < n; i++) {
            b[static_cast<std::size_t>(c) * ldim + i] += r[static_cast<std::size_t>(c) * n + i];
        }
    }
}

class LUContextManager {
public:
    LUContextManager() = default;

    LUContextManager(const LUContextManager&) = delete;

    ~LUContextManager() = default;

    LUContextManager& operator=(const LUContextManager&) = delete;

    LUContext& createContext(const std::string& id);

    LUContext& findContext(const std::string& id);

    void removeContext(const std::string& id);

private:
    std::map<std::string, std::unique_ptr<LUContext>> _contexts;
    std::mutex _mutex;
};

LUContext& LUContextManager::createContext(const std::string& id) {
    std::lock_guard<std::mutex> lk(_mutex);
    if (_contexts.find(id) != _contexts.end()) {
        throw std::runtime_error("Context " + id + " already exists");
    }
    std::unique_ptr<LUContext> context(new LUContext());
    auto it = _contexts.insert(std::make_pair(id, std::move(context)));
    return *it.first->second;
}

LUContext& LUContextManager::findContext(const std::string& id) {
    std::lock_guard<std::mutex> lk(_mutex);
    auto it = _contexts.find(id);
    if (it == _contexts.end()) {
        throw std::runtime_error("Context " + id + " not found");
    }
    return *it->second;
}

void LUContextManager::removeContext(const std::string& id) {
    std::lock_guard<std::mutex> lk(_mutex);
    _contexts.erase(id);
}

std::unique_ptr<LUContextManager> MANAGER(new LUContextManager());

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Class:     com_powsybl_math_matrix_SparseLUDecomposition
 * Method:    init
 * Signature: (Ljava/lang/String;[I[I[D)V
 */
JNIEXPORT void JNICALL Java_com_powsybl_math_matrix_SparseLUDecomposition_init(JNIEnv * env, jobject, jstring j_id, jintArray j_ap, jintArray j_ai, jdoubleArray j_ax) {
    try {
        std::string id = powsybl::jni::StringUTF(env, j_id).toStr();
        powsybl::jni::IntArray ap(env, j_ap);
        powsybl::jni::IntArray ai(env, j_ai);
        powsybl::jni::DoubleArray ax(env, j_ax);

        LUContext& context = MANAGER->createContext(id);
 
        if (klu_defaults(&context.common) == 0) {
            throw std::runtime_error("klu_defaults error " + context.error());
        }

        context.symbolic = klu_analyze(ap.length()-1, ap.get(), ai.get(), &context.common);
        if (!context.symbolic) {
            throw std::runtime_error("klu_analyze error " + context.error());
        }
        context.numeric = klu_factor(ap.get(), ai.get(), ax.get(), context.symbolic, &context.common);
        if (!context.numeric) {
            throw std::runtime_error("klu_factor error " + context.error());
        }
    } catch (const std::exception& e) {
        powsybl::jni::throwMatrixException(env, e.what());
    } catch (...) {
        powsybl::jni::throwMatrixException(env, "Unknown exception");
    }
}

/*
 * Class:     com_powsybl_math_matrix_SparseLUDecomposition
 * Method:    update
 * Signature: (Ljava/lang/String;[I[I[DD)D
 */
JNIEXPORT jdouble JNICALL Java_com_powsybl_math_matrix_SparseLUDecomposition_update(JNIEnv * env, jobject, jstring j_id, jintArray j_ap, jintArray j_ai, jdoubleArray j_ax,
                                                                                    jdouble rgrowthThreshold) {
    try {
        std::string id = powsybl::jni::StringUTF(env, j_id).toStr();
        powsybl::jni::IntArray ap(env, j_ap);
        powsybl::jni::IntArray ai(env, j_ai);
        powsybl::jni::DoubleArray ax(env, j_ax);

        LUContext& context = MANAGER->findContext(id);
        // the copy of a previous flagged refactorization is outdated
        context.flaggedMatrix = CscMatrix();
        // a refactorization is only attempted if a rgrowth threshold is given, and it might fail (for instance
        // because of a zero pivot with the previous pivot order) even if the matrix could be factorized from scratch
        bool refactored = false;
        if (rgrowthThreshold > 0) {
            if (context.refMaxU < 0 && context.numeric) {
                // reference of the growth of U, read before klu_refactor overwrites the last full factorization
                double maxL;
                maxFactors(context, maxL, context.refMaxU);
            }
            int ok = klu_refactor(ap.get(), ai.get(), ax.get(), context.symbolic, context.numeric, &context.common);
            refactored = ok != 0;
        }
        if (refactored) {
            double maxL;
            double maxU;
            maxFactors(context, maxL, maxU);
            if (maxL <= MAX_CERTIFIED_MULTIPLIER && maxU <= MAX_CERTIFIED_U_GROWTH * context.refMaxU) {
                // certified: used as is, without computing its rgrowth
                return 0.0;
            }
            int ok = klu_rgrowth(ap.get(), ai.get(), ax.get(), context.symbolic, context.numeric, &context.common);
            if (ok == 0) {
                throw std::runtime_error("klu_rgrowth error " + context.error());
            }
        }
        // if there is no valid refactorization or if rgrowth is too small we have to do a whole factorization
        if (!refactored || context.common.rgrowth < rgrowthThreshold) {
            factor(context, ap.get(), ai.get(), ax.get());
        } else {
            // flagged: its solutions are refined
            const int n = context.symbolic->n;
            context.flaggedMatrix.ap.assign(ap.get(), ap.get() + n + 1);
            context.flaggedMatrix.ai.assign(ai.get(), ai.get() + ap.get()[n]);
            context.flaggedMatrix.ax.assign(ax.get(), ax.get() + ap.get()[n]);
        }
        // rgrowth is only meaningful for a refactorization, 0 is returned otherwise (and, above, for a certified one)
        return refactored ? context.common.rgrowth : 0.0;
    } catch (const std::exception& e) {
        powsybl::jni::throwMatrixException(env, e.what());
    } catch (...) {
        powsybl::jni::throwMatrixException(env, "Unknown exception");
    }
    return 0;
}

/*
 * Class:     com_powsybl_math_matrix_SparseLUDecomposition
 * Method:    release
 * Signature: (Ljava/lang/String;)V
 */
JNIEXPORT void JNICALL Java_com_powsybl_math_matrix_SparseLUDecomposition_release(JNIEnv * env, jobject, jstring j_id) {
    try {
        std::string id = powsybl::jni::StringUTF(env, j_id).toStr();

        LUContext& context = MANAGER->findContext(id);

        if (klu_free_symbolic(&context.symbolic, &context.common) == 0) {
            throw std::runtime_error("klu_free_symbolic error " + context.error());
        }
        if (klu_free_numeric(&context.numeric, &context.common) == 0) {
            throw std::runtime_error("klu_free_numeric error " + context.error());
        }

        MANAGER->removeContext(id);
    } catch (const std::exception& e) {
        powsybl::jni::throwMatrixException(env, e.what());
    } catch (...) {
        powsybl::jni::throwMatrixException(env, "Unknown exception");
    }
}

/*
 * Class:     com_powsybl_math_matrix_SparseLUDecomposition
 * Method:    solve
 * Signature: (Ljava/lang/String;[DZ)V
 */
JNIEXPORT void JNICALL Java_com_powsybl_math_matrix_SparseLUDecomposition_solve(JNIEnv * env, jobject, jstring j_id, jdoubleArray j_b, jboolean transpose) {
    try {
        std::string id = powsybl::jni::StringUTF(env, j_id).toStr();
        powsybl::jni::DoubleArray b(env, j_b);

        LUContext& context = MANAGER->findContext(id);
        solve(context, b.get(), b.length(), 1, transpose);
    } catch (const std::exception& e) {
        powsybl::jni::throwMatrixException(env, e.what());
    } catch (...) {
        powsybl::jni::throwMatrixException(env, "Unknown exception");
    }
}

/*
 * Class:     com_powsybl_math_matrix_SparseLUDecomposition
 * Method:    solve2
 * Signature: (Ljava/lang/String;IILjava/nio/ByteBuffer;Z)V
 */
JNIEXPORT void JNICALL Java_com_powsybl_math_matrix_SparseLUDecomposition_solve2(JNIEnv * env, jobject, jstring j_id, jint m, jint n, jobject j_b, jboolean transpose) {
    try {
        std::string id = powsybl::jni::StringUTF(env, j_id).toStr();
        auto* b = static_cast<double*>(env->GetDirectBufferAddress(j_b));
        if (!b) {
           throw std::runtime_error("GetDirectBufferAddress error");
        }

        LUContext& context = MANAGER->findContext(id);
        solve(context, b, m, n, transpose);
    } catch (const std::exception& e) {
        powsybl::jni::throwMatrixException(env, e.what());
    } catch (...) {
        powsybl::jni::throwMatrixException(env, "Unknown exception");
    }
}

/*
 * Class:     com_powsybl_math_matrix_SparseMatrix
 * Method:    times
 * Signature: (II[I[I[DII[I[I[D)Lcom/powsybl/math/matrix/SparseMatrix;
 */
JNIEXPORT jobject JNICALL Java_com_powsybl_math_matrix_SparseMatrix_times(JNIEnv * env, jobject, jint m1, jint n1, jintArray j_ap1, jintArray j_ai1, jdoubleArray j_ax1, 
                                                                          jint m2, jint n2, jintArray j_ap2, jintArray j_ai2, jdoubleArray j_ax2) {
    try {
        powsybl::jni::IntArray ap1(env, j_ap1);
        powsybl::jni::IntArray ai1(env, j_ai1);
        powsybl::jni::DoubleArray ax1(env, j_ax1);
        powsybl::jni::IntArray ap2(env, j_ap2);
        powsybl::jni::IntArray ai2(env, j_ai2);
        powsybl::jni::DoubleArray ax2(env, j_ax2);

        cs_di a1;
        a1.nz = -1;
        a1.nzmax = ax1.length();
        a1.m = m1;
        a1.n = n1;
        a1.p = ap1.get();
        a1.i = ai1.get();
        a1.x = ax1.get();

        cs_di a2;
        a2.nz = -1;
        a2.nzmax = ax2.length();
        a2.m = m2;
        a2.n = n2;
        a2.p = ap2.get();
        a2.i = ai2.get();
        a2.x = ax2.get();

        cs_di* a3 = cs_di_multiply(&a1, &a2);

/*
        cs_di_print(&a1, 0);
        cs_di_print(&a2, 0);
        cs_di_print(a3, 0);
*/
    
        powsybl::jni::IntArray ap3(env, a3->p, a3->n + 1);
        powsybl::jni::IntArray ai3(env, a3->i, a3->nzmax);
        powsybl::jni::DoubleArray ax3(env, a3->x, a3->nzmax);
        jobject matrix = powsybl::jni::ComPowsyblMathMatrixSparseMatrix(env, a3->m, a3->n, ap3, ai3, ax3).obj();

        cs_free(a3);

        return matrix;
    } catch (const std::exception& e) {
        powsybl::jni::throwMatrixException(env, e.what());
    } catch (...) {
        powsybl::jni::throwMatrixException(env, "Unknown exception");
    }
    return nullptr;
}

/*
 * Class:     com_powsybl_math_matrix_SparseMatrix
 * Method:    transpose
 * Signature: (II[I[I[D)Lcom/powsybl/math/matrix/SparseMatrix;
 */
JNIEXPORT jobject JNICALL Java_com_powsybl_math_matrix_SparseMatrix_transpose(JNIEnv * env, jobject, jint m, jint n, jintArray j_ap, jintArray j_ai, jdoubleArray j_ax) {
    try {
        powsybl::jni::IntArray ap(env, j_ap);
        powsybl::jni::IntArray ai(env, j_ai);
        powsybl::jni::DoubleArray ax(env, j_ax);

        cs_di a;
        a.nz = -1;
        a.nzmax = ax.length();
        a.m = m;
        a.n = n;
        a.p = ap.get();
        a.i = ai.get();
        a.x = ax.get();

        cs_di* at = cs_di_transpose(&a, 1);

        powsybl::jni::IntArray apt(env, at->p, at->n + 1);
        powsybl::jni::IntArray ait(env, at->i, at->nzmax);
        powsybl::jni::DoubleArray axt(env, at->x, at->nzmax);
        jobject matrix = powsybl::jni::ComPowsyblMathMatrixSparseMatrix(env, at->m, at->n, apt, ait, axt).obj();

        cs_free(at);

        return matrix;
    } catch (const std::exception& e) {
        powsybl::jni::throwMatrixException(env, e.what());
    } catch (...) {
        powsybl::jni::throwMatrixException(env, "Unknown exception");
    }
    return nullptr;
}

/*
 * Class:     com_powsybl_math_matrix_SparseMatrix
 * Method:    add
 * Signature: (II[I[I[DII[I[I[DDD)Lcom/powsybl/math/matrix/SparseMatrix;
 */
JNIEXPORT jobject JNICALL Java_com_powsybl_math_matrix_SparseMatrix_add(JNIEnv * env, jobject,
                                                                        jint m1, jint n1, jintArray j_ap1, jintArray j_ai1, jdoubleArray j_ax1,
                                                                        jint m2, jint n2, jintArray j_ap2, jintArray j_ai2, jdoubleArray j_ax2,
                                                                        jdouble alpha, jdouble beta) {
    try {
        powsybl::jni::IntArray ap1(env, j_ap1);
        powsybl::jni::IntArray ai1(env, j_ai1);
        powsybl::jni::DoubleArray ax1(env, j_ax1);
        powsybl::jni::IntArray ap2(env, j_ap2);
        powsybl::jni::IntArray ai2(env, j_ai2);
        powsybl::jni::DoubleArray ax2(env, j_ax2);

        cs_di a1;
        a1.nz = -1;
        a1.nzmax = ax1.length();
        a1.m = m1;
        a1.n = n1;
        a1.p = ap1.get();
        a1.i = ai1.get();
        a1.x = ax1.get();

        cs_di a2;
        a2.nz = -1;
        a2.nzmax = ax2.length();
        a2.m = m2;
        a2.n = n2;
        a2.p = ap2.get();
        a2.i = ai2.get();
        a2.x = ax2.get();

        cs_di* a3 = cs_di_add(&a1, &a2, alpha, beta);

        powsybl::jni::IntArray ap3(env, a3->p, a3->n + 1);
        powsybl::jni::IntArray ai3(env, a3->i, a3->nzmax);
        powsybl::jni::DoubleArray ax3(env, a3->x, a3->nzmax);
        jobject matrix = powsybl::jni::ComPowsyblMathMatrixSparseMatrix(env, a3->m, a3->n, ap3, ai3, ax3).obj();

        cs_free(a3);

        return matrix;
    } catch (const std::exception& e) {
        powsybl::jni::throwMatrixException(env, e.what());
    } catch (...) {
        powsybl::jni::throwMatrixException(env, "Unknown exception");
    }
    return nullptr;
}

#ifdef __cplusplus
}
#endif
