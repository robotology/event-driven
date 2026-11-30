/*
 *   Copyright (C) 2017 Event-driven Perception for Robotics
 *   Author: arren.glover@iit.it
 *           valentina.vasco@iit.it
 *           chiara.bartolozzi@iit.it
 *           massimiliano.iacono@iit.it
 *
 *   This program is free software: you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation, either version 3 of the License, or
 *   (at your option) any later version.
 *
 *   This program is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *   GNU General Public License for more details.
 *
 *   You should have received a copy of the GNU General Public License
 *   along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "drawers.h"
#include <mutex>
#include <algorithm>

using namespace ev;

namespace {
std::mutex g_slowmo_mutex;
bool g_slowmo_active = false;
double g_slowmo_started_at = 0.0;
std::uint64_t g_slowmo_epoch = 0;
}

// INTERFACE //
// ========= //
std::string drawerInterface::drawerName()
{
    return name;
}

void drawerInterface::run()
{
    syncSlowmoState();
    if (slowmoTimedOut()) {
        disableGlobalSlowmo();
        syncSlowmoState();
    }

    double nds = updateImage();
    bool updated = (nds != data_stamp);
    data_stamp = nds;

    if(yarp_publish) {
        if (updated) {
            if (canvas.channels() == 3)
                image_port.prepare().copy(yarp::cv::fromCvMat<yarp::sig::PixelRgb>(canvas));
            else
                image_port.prepare().copy(yarp::cv::fromCvMat<yarp::sig::PixelMono>(canvas));
            yarp::os::Stamp canvas_stamp = {++sequence_number, data_stamp};
            image_port.setEnvelope(canvas_stamp);
            image_port.write();
        }
    } else {
        if (cv::getWindowProperty(name, cv::WND_PROP_ASPECT_RATIO) < 0)
            askToStop();

        if (updated)
            cv::imshow(name, canvas);

        int key = cv::waitKey(1);
        if (key == ' ')
            toggleGlobalSlowmo();
        else if(key == '\e')
            askToStop();
    }
}

void drawerInterface::syncSlowmoState()
{
    std::uint64_t epoch;
    bool active;
    double started_at;
    {
        std::lock_guard<std::mutex> lock(g_slowmo_mutex);
        epoch = g_slowmo_epoch;
        active = g_slowmo_active;
        started_at = g_slowmo_started_at;
    }

    if (epoch == slowmo_epoch)
        return;

    bool was_active = slowmo_active;
    slowmo_active = active;
    slowmo_started_at = started_at;
    slowmo_epoch = epoch;

    if (!was_active && slowmo_active)
        onSlowmoEnter();
    else if (was_active && !slowmo_active)
        onSlowmoExit();
}

void drawerInterface::toggleGlobalSlowmo()
{
    std::lock_guard<std::mutex> lock(g_slowmo_mutex);
    g_slowmo_active = !g_slowmo_active;
    g_slowmo_started_at = g_slowmo_active ? yarp::os::Time::now() : 0.0;
    ++g_slowmo_epoch;
}

void drawerInterface::disableGlobalSlowmo()
{
    std::lock_guard<std::mutex> lock(g_slowmo_mutex);
    if (!g_slowmo_active)
        return;
    g_slowmo_active = false;
    g_slowmo_started_at = 0.0;
    ++g_slowmo_epoch;
}

bool drawerInterface::isGlobalSlowmoActive()
{
    std::lock_guard<std::mutex> lock(g_slowmo_mutex);
    return g_slowmo_active;
}

bool drawerInterface::slowmoTimedOut() const
{
    return slowmo_active && (yarp::os::Time::now() - slowmo_started_at >= slowmo_timeout_sec);
}

void drawerInterface::onSlowmoEnter()
{
}

void drawerInterface::onSlowmoExit()
{
}

bool drawerInterface::threadInit()
{

    if (name.empty())
    {
        yError() << "Drawer name not initialised";
        return false;
    }
    if(yarp_publish)
        return image_port.open(name + "/image:o");
    else{
        cv::namedWindow(name, cv::WINDOW_NORMAL);
        cv::resizeWindow(name, 960, (int)(960.0 * img_size.height / (double)img_size.width));
    }

    return true;
}


// INTERFACE-AE //
// ============ //
bool drawerInterfaceAE::initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote) 
{
    this->name = name;
    std::stringstream ss;
    ss << "/vFramer/" << (int)(yarp::os::Time::now())<< "/AE:i";
    yarp::os::Time::delay(1);
    this->portName = ss.str();
    this->sourceName = remote;
    this->yarp_publish = yarp_publish;
    this->img_size = {width, height};
    if(window_size > 0.0)
        this->window_size = window_size;
    bool success = input.open(portName);
    connectToRemote();
    return success;
}

void drawerInterfaceAE::connectToRemote() 
{
    if(input.getInputCount() == 0 && !sourceName.empty())
        yarp::os::Network::connect(sourceName, portName, "fast_tcp");
}

void drawerInterfaceAE::threadRelease()
{
    input.stop();
}

void drawerInterfaceAE::onSlowmoEnter()
{
    auto stats = input.stats_all();
    slowmo_cursor_time = stats.timestamp > 0.0 ? stats.timestamp : data_stamp;
    slowmo_cursor_valid = true;
    flush_on_resume = false;
}

void drawerInterfaceAE::onSlowmoExit()
{
    slowmo_cursor_valid = false;
    flush_on_resume = true;
}

ev::info drawerInterfaceAE::readEventsForDisplay(bool use_temporal_window, double slowmo_display_window_sec)
{
    if (flush_on_resume) {
        double live_window = window_size > 0.0 ? window_size : slowmo_window_sec;
        input.readSlidingWinT(live_window, false);
        flush_on_resume = false;
    }

    if (slowmo_active) {
        if (!slowmo_cursor_valid)
            onSlowmoEnter();
        double slowmo_window_for_display = slowmo_display_window_sec > 0.0 ?
            slowmo_display_window_sec : slowmo_window_sec;
        slowmo_cursor_time += slowmo_window_sec;
        return input.readSlidingWinT(slowmo_window_for_display, slowmo_cursor_time);
    }

    if (use_temporal_window)
        return input.readSlidingWinT(window_size, false);
    return input.readAll(false);
}

//    GREY   //
// ========= //
inline void draw_grey(const AE &v, cv::Mat &canvas) 
{
    auto &pixel = canvas.at<cv::Vec3b>(v.y, v.x);
    if (v.p) {
        if (pixel[0] + 50 > 255) pixel[0] = 255;
        else pixel[0] += 50;
    } else {
        pixel = black;
    }
}

double greyDrawer::updateImage()
{
    //make sure the canvas is sized correctly
    if(canvas.empty())
        canvas = cv::Mat(img_size, CV_8UC3);
    else
        canvas = grey;

    //get new events
    ev::info inf = readEventsForDisplay(true, window_size);

    //paint the events onto the canvas
    for (auto &v : input)
        draw_grey(v, canvas);
    return inf.timestamp;

}

//    ISO    //
// ========= //
bool isoDrawer::initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote)
{
    bool success = drawerInterfaceAE::initialise(name, height, width, window_size, yarp_publish, remote);
    img_size = iso_drawer.init(height, width, this->window_size);
    return success;
}

double isoDrawer::updateImage()
{
    
    const static int max_events_to_draw = 5e7;
    if(canvas.empty()) {
        canvas = cv::Mat(img_size, CV_8UC3);
        canvas.setTo(white);
    }

    ev::info inf = readEventsForDisplay(true, window_size);
    int step = inf.count / max_events_to_draw; // a maximum of events to draw

    canvas.setTo(white);
    iso_drawer.time_draw< window<AE>::iterator >(canvas, input.begin(), input.end(), inf.count);

    return inf.timestamp;
}


// BLACK DRAW //
// =========== //
double blackDrawer::updateImage()
{
    if(canvas.empty())
        canvas = cv::Mat(img_size, CV_8UC3);
    else
        canvas = black;

    ev::info inf = readEventsForDisplay(true);

    for (auto &v : input)
        canvas.at<cv::Vec3b>(v.y, v.x) = white;
    return inf.timestamp;
}

// FLOW DRAW //
// =========== //


bool rtFlowDrawer::initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote)
{
    // BLOCK, n, d, update#, max_dt, tolerance, SMOOTH
    sample_sparse = cv::Mat(height, width, CV_8UC3, cv::Vec3b(255, 255, 255));
    zrt_flow.initialise({width, height}, block_size, max_n, con_d, con_upd, trip_tol, smooth);
    sample = cv::Mat(height, width, CV_8UC3);
    vt = std::thread([this]{updateFlowBuffer();});
    et = std::thread([this]{updateEvents();});
    return drawerInterfaceAE::initialise(name, height, width, window_size, yarp_publish, remote);
}

void rtFlowDrawer::onSlowmoEnter()
{
    drawerInterfaceAE::onSlowmoEnter();
    std::lock_guard<std::mutex> lock(flow_vis_mutex);
    flow_chunk_anchor_valid = false;
}

void rtFlowDrawer::onSlowmoExit()
{
    drawerInterfaceAE::onSlowmoExit();
    std::lock_guard<std::mutex> lock(flow_vis_mutex);
    flow_vis_buffer.clear();
    flow_chunk_anchor_valid = false;
}

void rtFlowDrawer::updateFlowBuffer()
{
    input.readPacket(true);
    while(input.isRunning()) {
        double tic = yarp::os::Time::now();
        zrt_flow.update();
        rate = ((yarp::os::Time::now() - tic) + rate)*0.5;
        zrt_flow.makebgr().copyTo(sample);
    }

}

void rtFlowDrawer::updateEvents()
{
    while(true) {
        auto this_inf = input.readAll(true);
        if(input.isStopping())
            break;

        bool slowmo_now = isGlobalSlowmoActive();
        std::vector<flowVisEvent> buffered_events;
        if(slowmo_now)
            buffered_events.reserve(this_inf.count);
        
        inf.duration += this_inf.duration*0.3; 
        
        double tic = yarp::os::Time::now();
        for (auto v = input.begin(); v != input.end(); v++) {
            zrt_flow.add(v->x, v->y, v.timestamp());
            cv::Vec3b colour = white - sample.at<cv::Vec3b>(v->y, v->x);
            if(slowmo_now)
                buffered_events.push_back({v->x, v->y, v.timestamp(), colour});
            else
                sample_sparse.at<cv::Vec3b>(v->y, v->x) = colour;
        }

        if(slowmo_now && !buffered_events.empty()) {
            std::lock_guard<std::mutex> lock(flow_vis_mutex);
            flow_vis_buffer.insert(flow_vis_buffer.end(), buffered_events.begin(), buffered_events.end());
        }
        proc_time += (yarp::os::Time::now() - tic)*0.3;
        inf.count += this_inf.count*0.3;
        packets += 1 * 0.3;
        inf.timestamp = this_inf.timestamp;
    }
}

double rtFlowDrawer::updateImage()
{
    if(canvas.empty())
        canvas = cv::Mat(cv::Size(img_size.width, img_size.height), CV_8UC3);

    bool rendered_chunk = true;
    if(slowmo_active) {
        std::lock_guard<std::mutex> lock(flow_vis_mutex);
        if(!flow_vis_buffer.empty()) {
            if(!flow_chunk_anchor_valid) {
                flow_chunk_anchor_ts = flow_vis_buffer.front().timestamp;
                flow_chunk_anchor_valid = true;
            }

            double chunk_end = flow_chunk_anchor_ts + slowmo_window_sec;
            while(!flow_vis_buffer.empty() && flow_vis_buffer.front().timestamp <= chunk_end) {
                auto &e = flow_vis_buffer.front();
                sample_sparse.at<cv::Vec3b>(e.y, e.x) = e.colour;
                flow_vis_buffer.pop_front();
            }
            flow_chunk_anchor_ts = chunk_end;
        } else {
            flow_chunk_anchor_valid = false;
            rendered_chunk = false;
        }
    }

    if(slowmo_active && !rendered_chunk)
        return flow_last_render_stamp;

    sample_sparse.copyTo(canvas);
    sample_sparse = white;

    static int bar_h = img_size.height/2 - 20;

    double duration_safe = std::max(inf.duration, 1.0e-9);
    double packets_safe = std::max(packets, 1.0e-9);
    double rate_safe = std::max(rate, 1.0e-9);
    double events_per_second = inf.count / duration_safe;

    int pix_rate = std::clamp((int)(bar_h * events_per_second / 50.0e6), 0, bar_h);
    cv::rectangle(canvas, {10, 10+bar_h-pix_rate, 20, pix_rate}, blue, cv::FILLED);
    int pix_late = std::clamp((int)(bar_h * proc_time / (packets_safe * 0.005)), 0, bar_h); //0.01 is 10 ms
    cv::rectangle(canvas, {10, img_size.height/2+10 + bar_h-pix_late, 20, pix_late}, orange, cv::FILLED);

    cv::rectangle(canvas, {10, 10, 20, bar_h}, {0, 0, 0}, 2);
    cv::putText(canvas, "50M ev/s", {35, 30}, cv::FONT_HERSHEY_PLAIN, 2.0, {0, 0, 0}, 2, cv::LINE_AA, false);
    cv::putText(canvas, "Event Rate", {35, img_size.height/2-10}, cv::FONT_HERSHEY_PLAIN, 2.0, {0, 0, 0}, 2, cv::LINE_AA, false);
    for(int i = 10; i < bar_h; i+=bar_h/5)
        cv::line(canvas, {10, i}, {30, i}, {0, 0, 0});

    cv::rectangle(canvas, {10, img_size.height/2+10, 20, bar_h}, {0, 0, 0}, 2);
    cv::putText(canvas, "5 ms", {35, img_size.height/2+30}, cv::FONT_HERSHEY_PLAIN, 2.0, {0, 0, 0}, 2, cv::LINE_AA, false);
    cv::putText(canvas, "Latency", {35, img_size.height-10}, cv::FONT_HERSHEY_PLAIN, 2.0, {0, 0, 0}, 2, cv::LINE_AA, false);
    for(int i = img_size.height/2+10; i < img_size.height/2+10+bar_h; i+=bar_h/5)
        cv::line(canvas, {10, i}, {30, i}, {0, 0, 0});

    yInfo() << int(inf.duration * 1.0e6 / packets_safe) << "us|" << int(1.0/rate_safe) << "hz|" << packets << " packets|" << events_per_second << "events/second";
    inf.duration *= 0.7;
    inf.count *= 0.7;
    packets *= 0.7;
    proc_time *= 0.7;
 
    flow_last_render_stamp = inf.timestamp;
    return flow_last_render_stamp;//::os::Time::now();//inf.timestamp;
}

void rtFlowDrawer::threadRelease()
{
    input.stop();
    vt.join();
    et.join();
}

// EROS DRAW //
// =========== //
bool erosDrawer::initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote)
{
    EROS_vis.init(width, height, this->kernelSize, this->decay);
    return drawerInterfaceAE::initialise(name, height, width, window_size, yarp_publish, remote);
}

double erosDrawer::updateImage()
{
    if(canvas.empty())
        canvas = cv::Mat(img_size, CV_8UC3);

    ev::info inf = readEventsForDisplay(false);

    for (auto &v : input)
        EROS_vis.update(v.x, v.y);

    cv::Mat inter;
    EROS_vis.getSurface().convertTo(inter, CV_8U, 255);
    cv::medianBlur(inter, inter, 3);
    cv::GaussianBlur(inter, inter, {3, 3}, -1);
    cv::normalize(inter, inter, 0, 512, CV_MINMAX);
    cv::cvtColor(inter, canvas, cv::COLOR_GRAY2BGR);
    return inf.timestamp;
}

// SCARF DRAW //
// =========== //
bool scarfDrawer::initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote)
{
    scarf.initialise({width, height}, block, alpha, C);
    vt = std::thread([this]{updateScarfRep();});
    return drawerInterfaceAE::initialise(name, height, width, window_size, yarp_publish, remote);
}

void scarfDrawer::updateScarfRep()
{
    input.readAll(true);
    while (input.isRunning()) {

        ev::info inf = input.readAll(true);
        double tic = yarp::os::Time::now();
        for (auto &v : input) scarf.update(v.x, v.y, v.p);
        meas_t += yarp::os::Time::now() - tic;
        meas_c += inf.count;
        scarf_time = inf.timestamp;
    }
}

double scarfDrawer::updateImage()
{
    if(canvas.empty())
        canvas = cv::Mat(img_size, CV_8UC3);

    cv::Mat inter;
    static std::stringstream ss;
    scarf.getSurface().convertTo(inter, CV_8U, 255);
    inter = 255 - inter;
    cv::cvtColor(inter, canvas, cv::COLOR_GRAY2BGR);

    //update the maximum rate
    static double mr = 0.0;
    if(meas_c/meas_t > mr) {
        mr = meas_c/meas_t;
        ss.str("");
        ss << std::fixed << std::setprecision(1) << (0.000001*mr) << " x10^6 v/s";
    }
    //reset the maximum rate every second
    static int i = 0;
    if(i++ * getPeriod() > 1) {
        i = 0; meas_c = 0; meas_t = 0; mr = 0;
    }

    cv::putText(canvas, ss.str(), {30,30}, cv::FONT_HERSHEY_PLAIN, 2.0, {100, 100, 100});

    return scarf_time;
}

//    CORNER    //
// ========= //
bool cornerDrawer::initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote)
{
    bool success = drawerInterfaceAE::initialise(name, height, width, window_size, yarp_publish, remote);
    img_size = iso_drawer.init(height, width, this->window_size);
    cd.initialise(height, width, 14);
    return success;
}

double cornerDrawer::updateImage()
{
    if(canvas.empty())
        canvas = cv::Mat(img_size, CV_8UC3);
    else
        canvas = white;

    ev::info inf = readEventsForDisplay(false);

    cd.detect<window<AE>::iterator>(input.begin(), input.end(), corner_q);

    int number_to_erase = corner_q.size() - 300000;
    if(number_to_erase > 0)
        corner_q.erase(corner_q.begin(), corner_q.begin() + number_to_erase);

    iso_drawer.count_draw< std::deque<AE>::iterator >(canvas, corner_q.begin(), corner_q.end(), corner_q.size());
    return inf.timestamp;
    
}

void cornerDrawer::threadRelease()
{
    cd.stop();
}

// AEDSAE DRAW //
// =========== //
bool aedsaeDrawer::initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote)
{
    aedsae.initialise({width, height}, deltat, lambda);
    return drawerInterfaceAE::initialise(name, height, width, window_size, yarp_publish, remote);
}

double aedsaeDrawer::updateImage()
{
    if(canvas.empty())
        canvas = cv::Mat(img_size, CV_8UC3);

    ev::info inf = readEventsForDisplay(false);

    for(auto v = input.begin(); v != input.end(); v++)
        aedsae.update(v->x, v->y, v.timestamp(), v->p);

    cv::Mat inter;
    aedsae.getSurface().convertTo(inter, CV_8U, 255.0);
    cv::cvtColor(inter, canvas, cv::COLOR_GRAY2BGR);
    return inf.timestamp;
}

// CHAINSAE DRAW //
// =========== //
bool chainsaeDrawer::initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote)
{
    chainsae.initialise({width, height});
    return drawerInterfaceAE::initialise(name, height, width, window_size, yarp_publish, remote);
}

double chainsaeDrawer::updateImage()
{
    if(canvas.empty())
        canvas = cv::Mat(img_size, CV_8UC3);

    ev::info inf = readEventsForDisplay(false);

    for(auto v = input.begin(); v != input.end(); v++)
        chainsae.update(v->x, v->y, v.timestamp(), v->p);

    cv::Mat inter;
    chainsae.getSurface().convertTo(inter, CV_8U, 255.0);
    cv::cvtColor(255 - inter, canvas, cv::COLOR_GRAY2BGR);
    return inf.timestamp;
}

// AAE DRAW //
// =========== //
bool aaeDrawer::initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote)
{
    aae.initialise({width, height}, bs);
    return drawerInterfaceAE::initialise(name, height, width, window_size, yarp_publish, remote);
}

double aaeDrawer::updateImage()
{
    if(canvas.empty())
        canvas = cv::Mat(img_size, CV_8UC3);

    ev::info inf = readEventsForDisplay(false);

    for(auto v = input.begin(); v != input.end(); v++)
        aae.update(v->x, v->y, v.timestamp(), v->p);

    cv::Mat inter;
    aae.getSurface().convertTo(inter, CV_8U, 255.0);
    cv::cvtColor(255 - inter, canvas, cv::COLOR_GRAY2BGR);
    return inf.timestamp;
}

// bool flowDrawer::initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote)
// {
//     sae_p = cv::Mat(height, width, CV_64F, 0.0);
//     sae_n = cv::Mat(height, width, CV_64F, 0.0);
//     sae_p_live = cv::Mat(height, width, CV_64F, 0.0);
//     sae_n_live = cv::Mat(height, width, CV_64F, 0.0);
//     mask = cv::Mat(height, width, CV_8U, cv::Scalar(0));
//     mask_live = cv::Mat(height, width, CV_8U, cv::Scalar(0));
//     // initialize for sae and grid size by zc
//     flow_rep.initialise(sae_p, sae_n, 20);
//     nf.initialise(width, height);
//     nf.use_temporal_filter(0.1);
//     vt = std::thread([this]{updateSAE();});
//     return drawerInterfaceAE::initialise(name, height, width, window_size, yarp_publish, remote);
// }

// void flowDrawer::updateSAE()
// {
//     input.readAll(true);
//     while (input.isRunning()) {
//         ev::info inf = input.readAll(true);
//         for (auto v = input.begin(); v != input.end(); v++)
//         {
//             if (v->p) // only check positive events
//                 sae_p_live.at<double>(v->y, v->x) = v.timestamp();
//             else
//                 sae_n_live.at<double>(v->y, v->x) = v.timestamp();
//             //canvas.at<cv::Vec3b>(v->y, v->x) = flow_rep.flowbgr.at<cv::Vec3b>(v->y, v->x);
//             mask_live.at<uchar>(v->y, v->x) = 1;
//         }
        
//         //mask_live.copyTo(mask);
//         //mask_live.setTo(0);
//         tic_live = inf.timestamp;
//     }
    

// }

// double flowDrawer::updateImage()
// {

//     if(canvas.empty())
//         canvas = cv::Mat(img_size, CV_8UC3);
//     else
//         canvas = white;

//     double toc = yarp::os::Time::now();
//     sae_p_live.copyTo(sae_p);
//     sae_n_live.copyTo(sae_n);
//     mask_live.copyTo(mask);
//     mask_live.setTo(0);
//     tic = tic_live;


//     flow_rep.update(tic);
//     flow_rep.makebgr().copyTo(canvas, mask);
//     //canvas = canvas.mul(mask);
//     // for(auto v = input.begin(); v != input.end(); v++) {
//     //     //sae.at<double>(v->y, v->x) = v.timestamp();
//     //     canvas.at<cv::Vec3b>(v->y, v->x) = flow_rep.flowbgr.at<cv::Vec3b>(v->y, v->x);
//     // }


//     // std::cout<<float((end-start)/CLOCKS_PER_SEC)<<std::endl;
//     std::stringstream  output_freq;
//     output_freq << std::fixed << std::setprecision(2) << 1.0 / (yarp::os::Time::now() - toc);
//     cv::putText(canvas, //target image
//             output_freq.str()+"HZ", //text
//             cv::Point(canvas.cols-150, canvas.rows), //top-left position
//             cv::FONT_HERSHEY_DUPLEX,
//             1.0,
//             CV_RGB(0, 0, 0), //font color
//             0.5);


//     return tic;
// }

// // BLOB DRAW //
// // ========= //

// const std::string blobDraw::drawtype = "BLOB";

// std::string blobDraw::getDrawType()
// {
//     return blobDraw::drawtype;
// }

// std::string blobDraw::getEventType()
// {
//     return AE::tag;
// }

// void blobDraw::draw(cv::Mat &image, const ev::vQueue &eSet, int vTime)
// {

//     if(eSet.empty()) return;
//     if(vTime < 0) vTime = eSet.back()->stamp;

//     ev::vQueue::const_reverse_iterator qi;
//     for(qi = eSet.rbegin(); qi != eSet.rend(); qi++) {


//         int dt = vTime - (*qi)->stamp;
//         if(dt < 0) dt += ev::vtsHelper::max_stamp;
//         if((unsigned int)dt > display_window) break;

//         auto aep = as_event<AE>(*qi);
//         if(!aep) continue;

//         int y = aep->y;
//         int x = aep->x;

//         if(flip) {
//             y = Ylimit - 1 - y;
//             x = Xlimit - 1 - x;
//         }

//         if(!aep->polarity)
//             image.at<cv::Vec3b>(y, x) = cv::Vec3b(0, 0, 0);
//     }

//     cv::medianBlur(image, image, 5);
//     cv::blur(image, image, cv::Size(5, 5));
// }

// // CIRCLE DRAW //
// // =========== //

// const std::string circleDraw::drawtype = "CIRC";

// std::string circleDraw::getDrawType()
// {
//     return circleDraw::drawtype;
// }

// std::string circleDraw::getEventType()
// {
//     return GaussianAE::tag;
// }

// void circleDraw::draw(cv::Mat &image, const vQueue &eSet, int vTime)
// {
//     cv::Scalar blue = CV_RGB(0, 0, 255);
//     cv::Scalar red = CV_RGB(255, 0, 0);

//     //update the 'persistence' the current state of each of the cluster ID's
//     for(vQueue::const_iterator qi = eSet.begin(); qi != eSet.end(); qi++) {
//         auto vp = is_event<GaussianAE>(*qi);
//         if(vp) {
//             persistance[vp->ID] = vp;
//         }
//     }

//     std::map<int, event<GaussianAE> >::iterator ci;
//     for(ci = persistance.begin(); ci != persistance.end(); ci++) {

//         auto v = ci->second;
//         if(v->polarity) continue;

//         if(v->x < 0 || v->x >= Xlimit || v->y < 0 || v->y >= Ylimit) continue;
//         if(v->sigxy >= v->sigx) continue;

//         cv::Point centr(v->x, v->y);
//         if(flip) {
//             centr.x = Xlimit - 1 - centr.x;
//             centr.y = Ylimit - 1 - centr.y;
//         }

//         cv::circle(image, centr, v->sigx - v->sigxy, red, 1.0);
//         cv::circle(image, centr, v->sigx + v->sigxy, red, 1.0);

//         continue;
//     }

//     for(ci = persistance.begin(); ci != persistance.end(); ci++) {

//         auto v = ci->second;
//         if(!v->polarity) continue;

//         if(v->x < 0 || v->x >= Xlimit || v->y < 0 || v->y >= Ylimit) continue;
//         if(v->sigxy >= v->sigx) continue;

//         cv::Point centr(v->x, v->y);
//         if(flip) {
//             centr.x = Xlimit - 1 - centr.x;
//             centr.y = Ylimit - 1 - centr.y;
//         }

//         cv::circle(image, centr, v->sigx - v->sigxy, blue, 1.0);
//         cv::circle(image, centr, v->sigx + v->sigxy, blue, 1.0);

//         continue;
//     }

// }

// // GRAY DRAW //
// // =========== //

// const std::string grayDraw::drawtype = "GRAY";

// std::string grayDraw::getDrawType()
// {
//     return grayDraw::drawtype;
// }

// std::string grayDraw::getEventType()
// {
//     return AddressEvent::tag;
// }

// void grayDraw::draw(cv::Mat &image, const ev::vQueue &eSet, int vTime)
// {
//     image = cv::Scalar(127, 127, 127);
//     if(eSet.empty()) return;
//     if(vTime < 0) vTime = eSet.back()->stamp;
//     ev::vQueue::const_reverse_iterator qi;
//     for(qi = eSet.rbegin(); qi != eSet.rend(); qi++) {

//         int dt = vTime - (*qi)->stamp;
//         if(dt < 0) dt += ev::vtsHelper::max_stamp;
//         if((unsigned int)dt > display_window) break;


//         auto aep = is_event<AddressEvent>(*qi);
//         int y = aep->y;
//         int x = aep->x;
//         if(flip) {
//             y = Ylimit - 1 - y;
//             x = Xlimit - 1 - x;
//         }

//         cv::Vec3b &cpc = image.at<cv::Vec3b>(y, x);

//         if(!aep->polarity)
//         {
//             cpc[0] = 0;
//             cpc[1] = 0;
//             cpc[2] = 0;
//         }
//         else
//         {
//             cpc[0] = 255;
//             cpc[1] = 255;
//             cpc[2] = 255;

//         }
//     }
// }










// // BINARY DRAW //
// // =========== //

// const std::string binaryDraw::drawtype = "BINARY";

// std::string binaryDraw::getDrawType()
// {
//     return binaryDraw::drawtype;
// }

// std::string binaryDraw::getEventType()
// {
//     return AddressEvent::tag;
// }

// void binaryDraw::draw(cv::Mat &image, const ev::vQueue &eSet, int vTime)
// {
//     image = cv::Scalar(255);

//     if(eSet.empty()) return;
//     if(vTime < 0) vTime = eSet.back()->stamp;

//     ev::vQueue::const_reverse_iterator qi;
//     for(qi = eSet.rbegin(); qi != eSet.rend(); qi++) {

//         int dt = vTime - (*qi)->stamp;
//         if (dt < 0) dt += ev::vtsHelper::max_stamp;
//         if ((unsigned int) dt > display_window) break;

//         auto aep = is_event<AddressEvent>(*qi);
//         if (!aep) continue;

//         int y = aep->y;
//         int x = aep->x;

//         if (flip) {
//             y = Ylimit - 1 - y;
//             x = Xlimit - 1 - x;
//         }

//         image.at<uchar>(y, x) = 0;
//     }
// }

// void binaryDraw::resetImage(cv::Mat &image)
// {
//     if(image.empty())
//         image = cv::Mat(Ylimit, Xlimit, CV_8UC1);
//     image.setTo(255);
// }
// // STEREO OVERLAY DRAW //
// // =================== //

// const std::string overlayStereoDraw::drawtype = "OVERLAY";

// std::string overlayStereoDraw::getDrawType()
// {
//     return overlayStereoDraw::drawtype;
// }

// std::string overlayStereoDraw::getEventType()
// {
//     return AddressEvent::tag;
// }

// void overlayStereoDraw::draw(cv::Mat &image, const ev::vQueue &eSet, int vTime)
// {
//     if(eSet.empty()) return;
//     if(vTime < 0) vTime = eSet.back()->stamp;
//     ev::vQueue::const_reverse_iterator qi;
//     for(qi = eSet.rbegin(); qi != eSet.rend(); qi++) {

//         int dt = vTime - (*qi)->stamp;
//         if(dt < 0) dt += ev::vtsHelper::max_stamp;
//         if((unsigned int)dt > display_window) break;


//         auto aep = is_event<AddressEvent>(*qi);
//         int y = aep->y;
//         int x = aep->x;
//         if(flip) {
//             y = Ylimit - 1 - y;
//             x = Xlimit - 1 - x;
//         }


//         cv::Vec3b &cpc = image.at<cv::Vec3b>(y, x);

//         if(cpc[0]==0 && cpc[1]==255 && cpc[2]==255) //skip marking already overlapping pixels
//             continue;
//         if(!aep->channel)
//         {
//             if(cpc[0]==0 && cpc[1]==0 && cpc[2]==255) //both left and right channel, mark YELLOW
//             {
//                 cpc[0]=0;
//                 cpc[1]=255;
//                 cpc[2]=255;
//             }
//             else   //only left channel, mark BLUE
//             {
//                 cpc[0]=255;
//                 cpc[1]=0;
//                 cpc[2]=0;
//             }
//         }
//         else
//         {
//             if(cpc[0]==255 && cpc[1]==0 && cpc[2]==0)   //both left and right channel, mark YELLOW
//             {
//                 cpc[0]=0;
//                 cpc[1]=255;
//                 cpc[2]=255;
//             }
//             else    //only right channel, mark RED
//             {
//                 cpc[0]=0;
//                 cpc[1]=0;
//                 cpc[2]=255;
//             }
//         }
//     }
// }

// // SAE DRAW //
// // =========== //

// const std::string saeDraw::drawtype = "SAE";

// std::string saeDraw::getDrawType()
// {
//     return saeDraw::drawtype;
// }

// std::string saeDraw::getEventType()
// {
//     return AddressEvent::tag;
// }

// void saeDraw::draw(cv::Mat &image, const ev::vQueue &eSet, int vTime)
// {
//     if(eSet.empty()) return;
//     if(vTime < 0) vTime = eSet.back()->stamp;
//     ev::vQueue::const_reverse_iterator qi;
//     for(qi = eSet.rbegin(); qi != eSet.rend(); qi++) {

//         int dt = vTime - (*qi)->stamp;
//         if(dt < 0) dt += ev::vtsHelper::max_stamp;
//         if((unsigned int)dt > display_window) break;

//         double decay = (double)dt / (double)display_window;

//         auto aep = is_event<AddressEvent>(*qi);

//         cv::Vec3b &cpc = image.at<cv::Vec3b>(aep->y, aep->x);
//         if(cpc != white)
//             continue;

//         if(aep->polarity)
//             cpc = aqua + (white - aqua) * decay;
//         else
//             cpc = violet + (white - violet) * decay;

//     }
// }

// // ACCELEROMETER DRAW //
// // ================== //

// const std::string accDraw::drawtype = "ACC";

// std::string accDraw::getDrawType()
// {
//     return accDraw::drawtype;
// }

// std::string accDraw::getEventType()
// {
//     return AddressEvent::tag;
// }

// void accDraw::draw(cv::Mat &image, const ev::vQueue &eSet, int vTime)
// {
//     cv::Scalar pos = CV_RGB(160, 0, 160);
//     cv::Scalar neg = CV_RGB(0, 60, 1);

//     int radius = 4;

//     if(image.empty()) {
//         image = cv::Mat(Ylimit, Xlimit, CV_8UC3);
//         image.setTo(255);
//     }

//     if(eSet.empty()) return;

//     ev::vQueue::const_reverse_iterator qi;
//     for(qi = eSet.rbegin(); qi != eSet.rend(); qi++) {


//         int dt = eSet.back()->stamp - (*qi)->stamp; // start with newest event
//         if(dt < 0) dt += ev::vtsHelper::maxStamp();
//         if(dt > (int)display_window) break;


//         auto aep = is_event<AddressEvent>(*qi);
//         int y = aep->y;
//         int x = aep->x;

//         if((x & 0xF) != 0xD) //accelerometer
//             continue;
//         x = (x & 0xFF);
//         if(aep->type == 0)
//             y = Ylimit - radius;
//         else {
//             if(y <= 127)
//                 y = radius + 100 + y * 100.0 / 127.0;
//             else
//                 y = radius + 100 + ((y) * 99.0 / 127.0 - 199.78); //negative half-plane
//             //x = x;
//         }

//         // decode the event here: i.e. do the mapping from the x value to x,y location on the image

//         // get the pixel: substitute with code to draw a circle from circleDrawer
//         y = Ylimit - y - 1;
//         cv::Point centr(x, y);

//         if(!aep->polarity)
//         {
//             cv::circle(image, centr, radius, pos, cv::FILLED);
//         }
//         else
//         {
//             cv::circle(image, centr, radius, neg, cv::FILLED);
//         }

//     }
// }


// // ISO (CIRC) //
// // ========= //

// const std::string isoCircDraw::drawtype = "ISO-CIRC";
// std::string isoCircDraw::getDrawType()
// {
//     return isoCircDraw::drawtype;
// }
// std::string isoCircDraw::getEventType()
// {
//     return ev::GaussianAE::tag;
// }
// void isoCircDraw::draw(cv::Mat &image, const ev::vQueue &eSet, int vTime)
// {
//     cv::Scalar blue = CV_RGB(0, 0, 255);
//     cv::Scalar red = CV_RGB(255, 0, 0);

//     if(eSet.empty()) return;

//     if(image.rows != imageheight || image.cols != imagewidth) {
//         yWarning() << "Could not draw isoCircDraw. Please draw ISO first";
//         return;
//     }

//     auto v = is_event<GaussianAE>(eSet.back());
//     //if(v->x < 0 || v->x >= Xlimit || v->y < 0 || v->y >= Ylimit) continue;

//     int px1 = v->x;
//     int py1 = v->y;
//     int pz1 = 0;

//     if(flip) {
//         px1 = Xlimit - 1 - px1;
//         py1 = Ylimit - 1 - py1;
//     }

//     int px2 = px1;
//     int py2 = py1;
//     int pz2 = Zlimit * (v->sigy / ev::vtsHelper::max_stamp) + 0.5;

//     pttr(px1, py1, pz1);
//     pttr(px2, py2, pz2);

//     px1 += imagexshift;
//     py1 += imageyshift;
//     px2 += imagexshift;
//     py2 += imageyshift;

//     if(px1 < 0) px1 = 0;
//     if(px1 >= imagewidth) px1 = imagewidth -1;
//     if(py1 < 0) py1 = 0;
//     if(py1 >= imageheight) py1 = imageheight -1;
//     if(px2 < 0) px2 = 0;
//     if(px2 >= imagewidth) px2 = imagewidth -1;
//     if(py2 < 0) py2 = 0;
//     if(py2 >= imageheight) py2 = imageheight -1;

//     cv::Point p1(px1, py1);
//     cv::Point p2(px2, py2);

//     if(v->polarity)
//         cv::line(image, p1, p2, blue, 2.0);
//     else
//         cv::line(image, p1, p2, red, 2.0);

// }

// // RASTER DRAW HEAD NETWORK//
// // ======= //

// const std::string rasterDrawHN::drawtype = "RASTER-HN";

// std::string rasterDrawHN::getDrawType()
// {
//     return rasterDrawHN::drawtype;
// }

// std::string rasterDrawHN::getEventType()
// {
//     return AddressEvent::tag;
// }

// void rasterDrawHN::initialise()
// {
//     Xlimit = 1024;
//     Ylimit = 1024;


//     time_scaler = (double) Xlimit / max_window;

//     std::vector<int> output_con1 = {61, 62, 63, 64, 65, 66, 67, 68, 69, 70};
//     std::vector<int> output_con2 = {71, 72, 73, 74, 75, 76, 77, 78, 79, 80};
//     std::vector<int> output_con3 = {34, 51, 54, 55, 56, 82, 58, 60, 59, 43};
//     std::vector<int> output_con4 = {44, 81, 46, 47, 48, 49, 50, 83, 52, 53};
//     std::vector<int> output_con5 = {84, 85, 86, 87, 88, 89, 90, 91, 42, 39};


//     int y = 7;

//     lines.push_back(5);
//     texts.push_back("unknown");

//     for(auto i : output_con5)
//         rmap[i] = y++;
//     lines.push_back(y + 2);
//     texts.push_back("vision");
//     y+= 5;

//     for(auto i : output_con1)
//         rmap[i] = y++;
//     lines.push_back(y + 2);
//     texts.push_back("yaw ring");
//     y+= 5;

//     for(auto i : output_con3)
//         rmap[i] = y++;
//     lines.push_back(y + 2);
//     texts.push_back("desired yaw");
//     y+= 5;

//     for(auto i : output_con2)
//         rmap[i] = y++;
//     lines.push_back(y + 2);
//     texts.push_back("pitch ring");
//     y+= 5;

//     for(auto i : output_con4)
//         rmap[i] = y++;
//     lines.push_back(y + 2);
//     texts.push_back("desired pitch");
//     y+= 3;

//     neuron_max = y;
//     neuron_min = 0;

// }

// void rasterDrawHN::draw(cv::Mat &image, const ev::vQueue &eSet, int vTime)
// {
//     if(eSet.empty()) return;
//     if(vTime < 0) vTime = eSet.back()->stamp;

//     for(auto i  = 0; i < lines.size(); i++) {
//         int y = (lines[i] - neuron_min) * ((double)Ylimit / (1 + neuron_max - neuron_min));
//         cv::line(image, cv::Point(0, y), cv::Point(Xlimit, y), aqua, 3);
//         cv::putText(image, texts[i], cv::Point(0, y), cv::FONT_HERSHEY_SIMPLEX, 1.0, black, 2);
//     }

//     for(auto qi = eSet.rbegin(); qi != eSet.rend(); qi++) {

//         int dt = vTime - (*qi)->stamp;
//         if(dt < 0) dt += ev::vtsHelper::max_stamp;

//         auto aep = is_event<AddressEvent>(*qi);

//         int y = rmap[aep->_coded_data];

//         neuron_max = std::max(neuron_max, y);
//         neuron_min = std::min(neuron_min, y);

//         y = (y - neuron_min) * ((double)Ylimit / (1 + neuron_max - neuron_min));
//         int x = dt * time_scaler;

//         if(flip) {
//             y = Ylimit - 1 - y;
//             x = Xlimit - 1 - x;
//         }

//         //image.at<cv::Vec3b>(y, x) = this->black;
//         cv::circle(image, cv::Point(x, y), 5, black, cv::FILLED);
//     }
// }
