
using System;
using System.Collections.Generic;
using UnityEngine;

public static class RigidRegistrationSolver
{
    public static bool TrySolve(
        IList<Vector3> source,
        IList<Vector3> target,
        out Matrix4x4 transform,
        out float rms,
        out string error)
    {
        transform = Matrix4x4.identity;
        rms = float.NaN;
        error = "";

        if (source == null || target == null ||
            source.Count != target.Count || source.Count < 3)
        {
            error = "At least 3 corresponding points are required.";
            return false;
        }

        if (!NonCollinear(source) || !NonCollinear(target))
        {
            error = "Points are too close or nearly collinear.";
            return false;
        }

        Vector3 cs = Vector3.zero;
        Vector3 ct = Vector3.zero;
        int n = source.Count;

        for (int i = 0; i < n; i++)
        {
            cs += source[i];
            ct += target[i];
        }

        cs /= n;
        ct /= n;

        // Cross-covariance: source * target^T
        double[,] s = new double[3, 3];

        for (int i = 0; i < n; i++)
        {
            Vector3 a = source[i] - cs;
            Vector3 b = target[i] - ct;

            double[] x = { a.x, a.y, a.z };
            double[] y = { b.x, b.y, b.z };

            for (int r = 0; r < 3; r++)
                for (int c = 0; c < 3; c++)
                    s[r, c] += x[r] * y[c];
        }

        double xx = s[0, 0], xy = s[0, 1], xz = s[0, 2];
        double yx = s[1, 0], yy = s[1, 1], yz = s[1, 2];
        double zx = s[2, 0], zy = s[2, 1], zz = s[2, 2];

        // Horn's symmetric quaternion matrix
        double[,] N = new double[4, 4];

        N[0, 0] = xx + yy + zz;
        N[0, 1] = N[1, 0] = yz - zy;
        N[0, 2] = N[2, 0] = zx - xz;
        N[0, 3] = N[3, 0] = xy - yx;

        N[1, 1] = xx - yy - zz;
        N[1, 2] = N[2, 1] = xy + yx;
        N[1, 3] = N[3, 1] = zx + xz;

        N[2, 2] = -xx + yy - zz;
        N[2, 3] = N[3, 2] = yz + zy;

        N[3, 3] = -xx - yy + zz;

        // Jacobi eigendecomposition of symmetric 4x4 matrix
        double[,] v = new double[4, 4];
        for (int i = 0; i < 4; i++) v[i, i] = 1.0;

        for (int iteration = 0; iteration < 80; iteration++)
        {
            int p = 0, q = 1;
            double largest = 0.0;

            for (int i = 0; i < 4; i++)
                for (int j = i + 1; j < 4; j++)
                    if (Math.Abs(N[i, j]) > largest)
                    {
                        largest = Math.Abs(N[i, j]);
                        p = i;
                        q = j;
                    }

            if (largest < 1e-12) break;

            double apq = N[p, q];
            double tau = (N[q, q] - N[p, p]) / (2.0 * apq);
            double t = tau >= 0
                ? 1.0 / (tau + Math.Sqrt(1.0 + tau * tau))
                : -1.0 / (-tau + Math.Sqrt(1.0 + tau * tau));

            double c0 = 1.0 / Math.Sqrt(1.0 + t * t);
            double s0 = t * c0;

            double app = N[p, p];
            double aqq = N[q, q];

            N[p, p] = app - t * apq;
            N[q, q] = aqq + t * apq;
            N[p, q] = N[q, p] = 0;

            for (int k = 0; k < 4; k++)
            {
                if (k != p && k != q)
                {
                    double kp = N[k, p];
                    double kq = N[k, q];

                    N[k, p] = N[p, k] = c0 * kp - s0 * kq;
                    N[k, q] = N[q, k] = s0 * kp + c0 * kq;
                }

                double vp = v[k, p];
                double vq = v[k, q];

                v[k, p] = c0 * vp - s0 * vq;
                v[k, q] = s0 * vp + c0 * vq;
            }
        }

        int best = 0;
        for (int i = 1; i < 4; i++)
            if (N[i, i] > N[best, best]) best = i;

        Quaternion rotation = new Quaternion(
            (float)v[1, best],
            (float)v[2, best],
            (float)v[3, best],
            (float)v[0, best]
        );

        rotation.Normalize();

        Vector3 translation = ct - rotation * cs;
        transform = Matrix4x4.TRS(
            translation, rotation, Vector3.one);

        double sumSquared = 0.0;

        for (int i = 0; i < n; i++)
        {
            Vector3 predicted =
                transform.MultiplyPoint3x4(source[i]);

            sumSquared +=
                (predicted - target[i]).sqrMagnitude;
        }

        rms = (float)Math.Sqrt(sumSquared / n);
        return true;
    }

    private static bool NonCollinear(IList<Vector3> points)
    {
        float longest = 0f;
        int a = 0, b = 0;

        for (int i = 0; i < points.Count; i++)
            for (int j = i + 1; j < points.Count; j++)
            {
                float d = (points[i] - points[j]).sqrMagnitude;

                if (d > longest)
                {
                    longest = d;
                    a = i;
                    b = j;
                }
            }

        if (longest < 0.0025f) return false;

        Vector3 baseline = points[b] - points[a];
        float maxPerpendicular = 0f;

        foreach (Vector3 point in points)
        {
            float d = Vector3.Cross(
                baseline, point - points[a]).magnitude
                / baseline.magnitude;

            maxPerpendicular = Mathf.Max(maxPerpendicular, d);
        }

        return maxPerpendicular >= 0.02f;
    }
}
