/**
 * MIT License
 *
 * Copyright (c) 2026 Chunyu Ju
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#ifndef RC_ESDF_H
#define RC_ESDF_H

#include <vector>
#include <Eigen/Core>

class RcEsdfMap
{
public:
    void initialize(double width_m, double height_m, double resolution);
    void generateFromPolygon(const std::vector<Eigen::Vector2d>& polygon);
    bool ready() const { return !edges_.empty(); }
    bool query(const Eigen::Vector2d& pos_body, double& dist,
               Eigen::Vector2d& grad) const;
    void visualizeEsdf(const std::vector<Eigen::Vector2d>& footprint);

private:
    struct Edge
    {
        Eigen::Vector2d start, end, delta, normal;
        double inv_length_sq;
    };

    std::vector<Edge> edges_;
    double width_m_ = 0.0;
    double height_m_ = 0.0;
    double resolution_ = 0.0;
};

#endif
