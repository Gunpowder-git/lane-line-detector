#include <opencv2/opencv.hpp>
#include <opencv2/core/utils/logger.hpp>
#include <iostream>
#include <vector>
#include <cmath>
#include <cstdio>

static bool imwrite_with_fallback(const std::string& primary,
    const std::string& fallback,
    const cv::Mat& img)
{
    bool ok = false;
    try {
        ok = cv::imwrite(primary, img);
    }
    catch (...) {
        ok = false;
    }
    if (!ok) {
        std::cerr << "[WARN] Failed to save: " << primary << "  -> saving fallback: " << fallback << std::endl;
        ok = cv::imwrite(fallback, img);
    }
    return ok;
}

static cv::Mat apply_roi(const cv::Mat& edges,
    const cv::Mat& origin_bgr,
    cv::Mat& roi_visualization_bgr)
{
    cv::Mat mask = cv::Mat::zeros(edges.size(), edges.type());

    const int h = edges.rows;
    const int w = edges.cols;

    // Trapezoid ROI (adjust if needed)
    std::vector<cv::Point> poly;
    poly.emplace_back((int)(0.10 * w), h);
    poly.emplace_back((int)(0.45 * w), (int)(0.60 * h));
    poly.emplace_back((int)(0.55 * w), (int)(0.60 * h));
    poly.emplace_back((int)(0.95 * w), h);

    std::vector<std::vector<cv::Point>> polys{ poly };

    cv::fillPoly(mask, polys, cv::Scalar(255));

    cv::Mat masked_edges;
    cv::bitwise_and(edges, mask, masked_edges);

    roi_visualization_bgr = origin_bgr.clone();
    cv::Mat overlay = roi_visualization_bgr.clone();
    cv::fillPoly(overlay, polys, cv::Scalar(0, 255, 0));
    cv::addWeighted(overlay, 0.25, roi_visualization_bgr, 0.75, 0, roi_visualization_bgr);
    cv::polylines(roi_visualization_bgr, polys, true, cv::Scalar(0, 200, 0), 2);

    return masked_edges;
}

static bool fit_lane_line(const std::vector<cv::Vec4i>& segments,
    bool want_left,
    int img_w,
    int img_h,
    cv::Point& out_p1,
    cv::Point& out_p2,
    double& A, double& B, double& C)
{
    std::vector<cv::Point> pts;
    pts.reserve(2000);

    for (const auto& s : segments) {
        int x1 = s[0], y1 = s[1], x2 = s[2], y2 = s[3];
        double dx = (double)(x2 - x1);
        double dy = (double)(y2 - y1);

        if (std::abs(dx) < 1e-6) continue; // ignore near-vertical segments
        double slope = dy / dx;

        // Reject near-horizontal segments
        if (std::abs(slope) < 0.30) continue;

        // Left lane usually has negative slope; right lane positive slope
        if (want_left && slope >= 0) continue;
        if (!want_left && slope <= 0) continue;

        // Reject segments on the wrong side of the image
        int xm = (x1 + x2) / 2;
        if (want_left && xm > (int)(0.55 * img_w)) continue;
        if (!want_left && xm < (int)(0.45 * img_w)) continue;

        pts.emplace_back(x1, y1);
        pts.emplace_back(x2, y2);
    }

    if (pts.size() < 2) return false;

    cv::Vec4f line;
    cv::fitLine(pts, line, cv::DIST_L2, 0, 0.01, 0.01);
    float vx = line[0], vy = line[1], x0 = line[2], y0 = line[3];

    if (std::abs(vx) < 1e-6 || std::abs(vy) < 1e-6) return false;

    int y_bottom = img_h;
    int y_top = (int)(0.60 * img_h);

    auto x_from_y = [&](int y)->int {
        float t = (y - y0) / vy;
        float x = x0 + t * vx;
        return (int)std::lround(x);
        };

    int x_bottom = x_from_y(y_bottom);
    int x_top = x_from_y(y_top);

    out_p1 = cv::Point(x_bottom, y_bottom);
    out_p2 = cv::Point(x_top, y_top);

    // Standard form Ax + By + C = 0 from two points
    A = (double)out_p1.y - (double)out_p2.y;
    B = (double)out_p2.x - (double)out_p1.x;
    C = (double)out_p1.x * (double)out_p2.y - (double)out_p2.x * (double)out_p1.y;

    double n = std::sqrt(A * A + B * B);
    if (n > 1e-9) { A /= n; B /= n; C /= n; }

    return true;
}

static std::string fmt6(double v)
{
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.6f", v);
    return std::string(buf);
}

int main()
{
    // Silence OpenCV INFO logs (optional)
    cv::utils::logging::setLogLevel(cv::utils::logging::LOG_LEVEL_ERROR);

    cv::Mat img = cv::imread("lane.jpg");
    if (img.empty()) {
        std::cerr << "[ERROR] Cannot read lane.jpg. Put lane.jpg into the EXE working directory." << std::endl;
        return -1;
    }

    cv::Mat gray, blur_img, edges;
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    cv::GaussianBlur(gray, blur_img, cv::Size(5, 5), 0);

    // Canny thresholds (tune if needed)
    cv::Canny(blur_img, edges, 50, 150);

    // Save Canny visualization
    cv::Mat edges_bgr;
    cv::cvtColor(edges, edges_bgr, cv::COLOR_GRAY2BGR);
    imwrite_with_fallback("canny_result.png", "canny.png", edges_bgr);

    // 3) ROI selection
    cv::Mat roi_vis;
    cv::Mat roi_edges = apply_roi(edges, img, roi_vis);
    imwrite_with_fallback("XuanZeQuYuKeShiHua.png", "roi_vis.png", roi_vis);

    // 4) Hough lines (probabilistic)
    std::vector<cv::Vec4i> linesP;
    cv::HoughLinesP(roi_edges, linesP,
        1, CV_PI / 180.0,
        30,   // threshold
        20,   // minLineLength
        30);  // maxLineGap

    // 5) Fit left and right lanes
    cv::Point L1, L2, R1, R2;
    double Al = 0, Bl = 0, Cl = 0;
    double Ar = 0, Br = 0, Cr = 0;

    bool has_left = fit_lane_line(linesP, true, img.cols, img.rows, L1, L2, Al, Bl, Cl);
    bool has_right = fit_lane_line(linesP, false, img.cols, img.rows, R1, R2, Ar, Br, Cr);

    // 6) Draw results
    cv::Mat out = img.clone();

    // Draw raw Hough segments (thin blue)
    for (const auto& s : linesP) {
        cv::line(out, cv::Point(s[0], s[1]), cv::Point(s[2], s[3]),
            cv::Scalar(255, 0, 0), 2);
    }

    // Draw fitted lanes (thick)
    if (has_left)  cv::line(out, L1, L2, cv::Scalar(0, 0, 255), 8);
    if (has_right) cv::line(out, R1, R2, cv::Scalar(0, 255, 255), 8);

    imwrite_with_fallback("JianCeJieGuo.png", "lane_result.png", out);

    // 7) Print equations and also render to an image
    if (has_left) {
        std::cout << "Left : " << fmt6(Al) << " x + " << fmt6(Bl) << " y + " << fmt6(Cl) << " = 0" << std::endl;
    }
    else {
        std::cout << "Left : (not found)" << std::endl;
    }
    if (has_right) {
        std::cout << "Right: " << fmt6(Ar) << " x + " << fmt6(Br) << " y + " << fmt6(Cr) << " = 0" << std::endl;
    }
    else {
        std::cout << "Right: (not found)" << std::endl;
    }

    cv::Mat text_img(260, 1100, CV_8UC3, cv::Scalar(255, 255, 255));
    int y = 60;
    cv::putText(text_img, "Lane line equations (Ax + By + C = 0)",
        cv::Point(20, y), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 0, 0), 2);

    y += 80;
    std::string lstr = has_left ? ("Left : " + fmt6(Al) + " x + " + fmt6(Bl) + " y + " + fmt6(Cl) + " = 0")
        : "Left : not found";
    std::string rstr = has_right ? ("Right: " + fmt6(Ar) + " x + " + fmt6(Br) + " y + " + fmt6(Cr) + " = 0")
        : "Right: not found";

    cv::putText(text_img, lstr, cv::Point(20, y), cv::FONT_HERSHEY_SIMPLEX, 0.85, cv::Scalar(0, 0, 0), 2);
    y += 60;
    cv::putText(text_img, rstr, cv::Point(20, y), cv::FONT_HERSHEY_SIMPLEX, 0.85, cv::Scalar(0, 0, 0), 2);

    imwrite_with_fallback("result.png", "equations.png", text_img);
    return 0;
}
