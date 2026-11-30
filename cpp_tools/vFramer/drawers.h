/*
 *   Copyright (C) 2017 Event-driven Perception for Robotics
 *   Author: arren.glover@iit.it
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

// \defgroup Visualisation Visualisation
// \defgroup vFramer vFramer
// \ingroup Visualisation
// \brief converts the event-stream to an yarpview-able image

#pragma once

#include <opencv2/opencv.hpp>
#include <yarp/os/all.h>
#include <yarp/sig/all.h>
#include <yarp/cv/Cv.h>
#include <event-driven/core.h>
#include <event-driven/vis.h>
#include <event-driven/algs.h>

#include <map>
#include <vector>
#include <string>
#include <cstdint>
#include <mutex>


class drawerInterface : public yarp::os::PeriodicThread {

protected:
    std::string name;
    std::string portName;
    std::string sourceName;
    cv::Mat canvas;
    yarp::os::Stamp canvas_stamp;
    cv::Size img_size;
    bool yarp_publish;
    yarp::os::BufferedPort< yarp::sig::FlexImage > image_port;
    double window_size;
    int sequence_number;
    double data_stamp;

    bool slowmo_active;
    double slowmo_started_at;
    double slowmo_window_sec;
    double slowmo_timeout_sec;
    std::uint64_t slowmo_epoch;

    void syncSlowmoState();
    void toggleGlobalSlowmo();
    void disableGlobalSlowmo();
    bool isGlobalSlowmoActive();
    bool slowmoTimedOut() const;
    virtual void onSlowmoEnter();
    virtual void onSlowmoExit();

    void run() override;
    bool threadInit() override;
    virtual double updateImage() = 0;

public:

    drawerInterface() : PeriodicThread(0.05), window_size(0.05), sequence_number(0), data_stamp(0.0),
        slowmo_active(false), slowmo_started_at(0.0), slowmo_window_sec(0.002), slowmo_timeout_sec(5.0), slowmo_epoch(0) {};
    std::string drawerName();
    virtual bool initialise(const std::string &name, int height, int width, double window_size, 
                        bool yarp_publish = false, const std::string &remote = "") = 0;
    virtual void connectToRemote() {};

};

class drawerInterfaceAE : public drawerInterface 
{
protected:
    ev::window<ev::AE> input;
    double slowmo_cursor_time;
    bool slowmo_cursor_valid;
    bool flush_on_resume;

    ev::info readEventsForDisplay(bool use_temporal_window, double slowmo_display_window_sec = -1.0);
    void onSlowmoEnter() override;
    void onSlowmoExit() override;
public:
    drawerInterfaceAE() : drawerInterface(), slowmo_cursor_time(0.0), slowmo_cursor_valid(false), flush_on_resume(false) {}
    virtual bool initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote = "") override;
    void connectToRemote() override;
    void threadRelease() override;
};

class greyDrawer : public drawerInterfaceAE {
protected:
    double updateImage() override;
public:
    greyDrawer(){window_size=0.1;}
};

class blackDrawer : public drawerInterfaceAE {
protected:
    double updateImage() override;
public:
    blackDrawer(){window_size=0.033;}
};

#include <list>
class rtFlowDrawer : public drawerInterfaceAE {
protected:
    struct flowVisEvent {
        unsigned int x;
        unsigned int y;
        double timestamp;
        cv::Vec3b colour;
    };

    int block_size{40};
    int max_n{80};
    int con_d{2};
    int con_upd{20};
    double trip_tol{0.125};
    int smooth{3};
    double rate{0.0};

    std::thread vt, et;
    void updateFlowBuffer();
    void updateEvents();
    ev::info inf; double packets{0.0}; double proc_time{0.0};

    ev::zrtFlow zrt_flow;
    double updateImage() override;
    cv::Mat sample;
    cv::Mat sample_sparse;
    std::deque<flowVisEvent> flow_vis_buffer;
    std::mutex flow_vis_mutex;
    bool flow_chunk_anchor_valid{false};
    double flow_chunk_anchor_ts{0.0};
    double flow_last_render_stamp{0.0};
    void onSlowmoEnter() override;
    void onSlowmoExit() override;

public:
    rtFlowDrawer(int blk_sz, int N, int D, int con_upd, double tol, int smooth): block_size(blk_sz), max_n(N), con_d(D), con_upd(con_upd), trip_tol(tol), smooth(smooth), drawerInterfaceAE(){};
    bool initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote = "") override;
    void threadRelease() override;
};

class isoDrawer : public drawerInterfaceAE {
protected:
    ev::isoImager iso_drawer;
    double updateImage() override;
    
public:
    isoDrawer(){window_size=1.0;}
    bool initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote = "") override;
};

class erosDrawer : public drawerInterfaceAE {
protected:
    int kernelSize {5};
    double decay {0.3};
    ev::EROS EROS_vis;
    double updateImage() override;
    
public:
    erosDrawer(int kernelSize, double decay): kernelSize(kernelSize), decay(decay), drawerInterfaceAE(){};
    bool initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote = "") override;
};

class scarfDrawer : public drawerInterfaceAE {
protected:
    ev::SCARF scarf;
    std::thread vt;
    int meas_c{0};
    double meas_t{0.0};
    double scarf_time{0.0};
    int block{10};
    double alpha{1.0};
    double C{0.3};
    void updateScarfRep();
    double updateImage() override;
    
public:
    scarfDrawer(int block, double alpha, double C): block(block), alpha(alpha), C(C), drawerInterfaceAE(){};
    bool initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote = "") override;
};

class cornerDrawer : public drawerInterfaceAE {
protected:

    std::deque<ev::AE> corner_q;
    ev::isoImager iso_drawer;
    ev::corner_detector cd;
    double updateImage() override;
    void threadRelease() override;
    
public:
    
    cornerDrawer(){window_size=1.0;}
    bool initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote = "") override;
};

class aedsaeDrawer : public drawerInterfaceAE {
protected:

    double lambda;
    double deltat;

    ev::AEDSAE aedsae;
    double updateImage() override;
    
public:
    aedsaeDrawer(double lambda, double deltat): lambda(lambda), deltat(deltat), drawerInterfaceAE(){};
    bool initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote = "") override;
};

class chainsaeDrawer : public drawerInterfaceAE {
protected:

    ev::chainSAE chainsae;
    double updateImage() override;
    
public:
    chainsaeDrawer(): drawerInterfaceAE(){};
    bool initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote = "") override;
};

class aaeDrawer : public drawerInterfaceAE {
protected:

    int bs;
    ev::AAE aae;
    double updateImage() override;
    
public:

    aaeDrawer(int bs): bs(bs), drawerInterfaceAE(){};
    bool initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote = "") override;
};

// class flowDrawer : public drawerInterfaceAE {
// protected:
//     cv::Mat sae_p, sae_p_live;
//     cv::Mat sae_n, sae_n_live;
//     cv::Mat mask, mask_live;
//     ev::vNoiseFilter nf;
//     std::thread vt;
//     void updateSAE();
//     double tic, tic_live;

//     ev::zrtFlow zrt_flow;
//     ev::zcflow flow_rep;
//     double updateImage() override;
// public:
//     flowDrawer(){window_size=0.033;};
//     bool initialise(const std::string &name, int height, int width, double window_size, bool yarp_publish, const std::string &remote = "") override;
// };

// class overlayStereoDraw : public vDraw {

// public:

//     static const std::string drawtype;
//     virtual void draw(cv::Mat &image, const ev::vQueue &eSet, int vTime);
//     virtual std::string getDrawType();
//     virtual std::string getEventType();

// };

// class saeDraw : public vDraw {

// public:

//     static const std::string drawtype;
//     virtual void draw(cv::Mat &image, const ev::vQueue &eSet, int vTime);
//     virtual std::string getDrawType();
//     virtual std::string getEventType();

// };

// class grayDraw : public vDraw {

// public:

//     static const std::string drawtype;
//     virtual void draw(cv::Mat &image, const ev::vQueue &eSet, int vTime);
//     virtual std::string getDrawType();
//     virtual std::string getEventType();

// };

// class blackDraw : public vDraw {

// public:

//     static const std::string drawtype;
//     virtual void draw(cv::Mat &image, const ev::vQueue &eSet, int vTime);
//     virtual std::string getDrawType();
//     virtual std::string getEventType();

// };

// class binaryDraw : public vDraw {

// public:

//     static const std::string drawtype;
//     virtual void draw(cv::Mat &image, const ev::vQueue &eSet, int vTime);
//     virtual std::string getDrawType();
//     virtual std::string getEventType();
//     virtual void resetImage(cv::Mat &image);
// };

// class circleDraw : public vDraw {

// protected:

//     std::map<int, ev::event<ev::GaussianAE>> persistance;
//     int stagnantCount;

// public:

//     static const std::string drawtype;
//     virtual void draw(cv::Mat &image, const ev::vQueue &eSet, int vTime);
//     virtual std::string getDrawType();
//     virtual std::string getEventType();

// };

// class blobDraw : public vDraw {

// public:

//     static const std::string drawtype;
//     virtual void draw(cv::Mat &image, const ev::vQueue &eSet, int vTime);
//     virtual std::string getDrawType();
//     virtual std::string getEventType();

// };

// class accDraw : public vDraw {

// public:

//     static const std::string drawtype;
//     virtual void draw(cv::Mat &image, const ev::vQueue &eSet, int vTime);
//     virtual std::string getDrawType();
//     virtual std::string getEventType();

// };

// class isoCircDraw : public isoDraw {

// public:

//     static const std::string drawtype;
//     virtual void draw(cv::Mat &image, const ev::vQueue &eSet, int vTime);
//     virtual std::string getDrawType();
//     virtual std::string getEventType();

// };

// class rasterDrawHN : public vDraw {

// protected:

//     float time_scaler;
//     int neuron_min;
//     int neuron_max;
//     std::map<int, int> rmap;
//     std::vector<int> lines;
//     std::vector<string> texts;

// public:

//     virtual void initialise();
//     static const std::string drawtype;
//     virtual void draw(cv::Mat &image, const ev::vQueue &eSet, int vTime);
//     virtual std::string getDrawType();
//     virtual std::string getEventType();

// };
