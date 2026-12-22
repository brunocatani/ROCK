#pragma once

namespace rock::debug_axis_math
{
    // FO4VR NiAVObject compose (0x1401A8D60) stores local basis in columns (Transpose()*v).
    template <class Matrix, class Vector>
    inline Vector rotateNiLocalToWorld(const Matrix& matrix, const Vector& vector)
    {
        return Vector{
            matrix.entry[0][0] * vector.x + matrix.entry[1][0] * vector.y + matrix.entry[2][0] * vector.z,
            matrix.entry[0][1] * vector.x + matrix.entry[1][1] * vector.y + matrix.entry[2][1] * vector.z,
            matrix.entry[0][2] * vector.x + matrix.entry[1][2] * vector.y + matrix.entry[2][2] * vector.z,
        };
    }
}
