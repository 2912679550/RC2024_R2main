#include "Openvino/yolov7_openvino.hpp"

openvino_yolov7::openvino_yolov7(const std::string &model_path) 
    : core(), model(core.read_model(model_path)), prep(model) {

    auto devices = core.get_available_devices();
    std::cout << "Available devices:" << std::endl;
    for (const auto& device : devices) {
        std::cout << device << std::endl;
    }

    output_num = model->get_output_size();
    prep.input().tensor().set_layout("NHWC").set_color_format(ov::preprocess::ColorFormat::BGR);
    prep.input().model().set_layout("NCHW");
    prep.input().preprocess().convert_color(ov::preprocess::ColorFormat::RGB).scale({255.0, 255.0, 255.0});
    // prep.input().preprocess().convert_element_type(ov::element::f32).scale({255.0, 255.0, 255.0});
    model = prep.build();
    compiled_model = core.compile_model(model, "CPU");
    // compiled_model = core.compile_model(model, "HETERO:GPU,CPU");
    // compiled_model = core.compile_model(model, "MULTI:CPU,GPU");
    input_port = compiled_model.input();
    infer_request = compiled_model.create_infer_request();
}

inline float openvino_yolov7::sigmoid(float x) {
    return static_cast<float>(1.f / (1.f + exp(-x)));
}

cv::Mat openvino_yolov7::letterbox(cv::Mat &src, int h, int w, std::vector<float> &padding) {
    // 多重约束下的图像缩放和填充
    int in_w = src.cols;
    int in_h = src.rows;
    int tar_w = w;
    int tar_h = h;
    float r = min(float(tar_h) / in_h, float(tar_w) / in_w);
    int inside_w = round(in_w * r);
    int inside_h = round(in_h * r);
    int padd_w = tar_w - inside_w;
    int padd_h = tar_h - inside_h;
    cv::Mat resize_img;

    // 调整图像大小
    resize(src, resize_img, cv::Size(inside_w, inside_h));

    // divide padding into 2 sides
    padd_w = padd_w / 2;
    padd_h = padd_h / 2;
    padding.push_back(padd_w);
    padding.push_back(padd_h);

    // 存储比例
    padding.push_back(r);
    int top = int(round(padd_h - 0.1));
    int bottom = int(round(padd_h + 0.1));
    int left = int(round(padd_w - 0.1));
    int right = int(round(padd_w + 0.1));

    // 添加边框
    copyMakeBorder(resize_img, resize_img, top, bottom, left, right, 0, cv::Scalar(114, 114, 114));
    return resize_img;
}

cv::Rect openvino_yolov7::scale_box(cv::Rect box, std::vector<float> &padding) {
    // 移除填充区域
    cv::Rect scaled_box;
    scaled_box.x = box.x - padding[0];
    scaled_box.y = box.y - padding[1];
    scaled_box.width = box.width;
    scaled_box.height = box.height;
    return scaled_box;
}

void openvino_yolov7::drawPred(int classId, float conf, cv::Rect& box, float ratio, float raw_h, float raw_w, cv::Mat &frame, const std::vector<std::string> &classes) {
    float x0 = box.x;
    float y0 = box.y;
    float x1 = box.x + box.width;
    float y1 = box.y + box.height;

    // 缩放到原始图像
    x0 = x0 / ratio;
    y0 = y0 / ratio;
    x1 = x1 / ratio;
    y1 = y1 / ratio;

    // 将边界框裁剪为图像范围
    x0 = std::max(std::min(x0, (float)(raw_w - 1)), 0.f);
    y0 = std::max(std::min(y0, (float)(raw_h - 1)), 0.f);
    x1 = std::max(std::min(x1, (float)(raw_w - 1)), 0.f);
    y1 = std::max(std::min(y1, (float)(raw_h - 1)), 0.f);

    // 选择颜色
    cv::Scalar color = COLORS[classId % COLORS.size()];

    // 绘制边框并将标签文本添加到原始图像
    cv::rectangle(frame, cv::Point(x0, y0), cv::Point(x1, y1), color, 1.5);
    std::string label = cv::format("%.2f", conf);
    if (!classes.empty())
    {
        CV_Assert(classId < (int)classes.size());
        label = classes[classId] + ": " + label;
    }
    int baseLine;
    cv::Size labelSize = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.4, 1, &baseLine);
    y0 = std::max(int(y0), labelSize.height);
    // cv::rectangle(frame, cv::Point(x0, y0 - round(1.5 * labelSize.height)), cv::Point(x0 + round(2 * labelSize.width), y0 + baseLine), color, cv::FILLED);
    cv::putText(frame, label, cv::Point(x0, y0), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(), 2);
    box.x = x0;
    box.y = y0;
    box.width = x1 - x0;
    box.height = y1 - y0;
}

void openvino_yolov7::generate_proposals(int stride, const float *feat, float prob_threshold, std::vector<Object> &objects){
    // 从候选框中获取预测结果
    // float anchors[18] = {12, 16, 19, 36, 40, 28, 36, 75, 76, 55, 72, 146, 142, 110, 192, 243, 459, 401};
    float anchors[18] = {22, 22, 33, 51, 62, 47, 72, 71, 93, 86, 87, 145, 119, 114, 157, 106, 166, 164};
    // float anchors[18] = {23, 22, 36, 54, 68, 46, 77, 76, 103, 93, 90, 152, 129, 122, 162, 102, 173, 179};
    // float anchors[18] = {10, 13, 16, 30, 33, 23, 30, 61, 62, 45, 59, 119, 116, 90, 156, 198, 373, 326};
    // float anchors[18] = {0, 1, 2, 3, 4, 5, 0, 1, 2, 3, 4, 5, 0, 1, 2, 3, 4, 5};
    int anchor_num = 3;
    int feat_w = 640 / stride;
    int feat_h = 640 / stride;
    int cls_num = 4;
    int anchor_group = 0;
    if (stride == 8)
        anchor_group = 0;
    if (stride == 16)
        anchor_group = 1;
    if (stride == 32)
        anchor_group = 2;

    // 3 x h x w x (4 + 5)
    for (int anchor = 0; anchor <= anchor_num - 1; anchor++)
    {
        for (int i = 0; i <= feat_h - 1; i++)
        {
            for (int j = 0; j <= feat_w - 1; j++)
            {
                float box_prob = feat[anchor * feat_h * feat_w * (cls_num + 5) + i * feat_w * (cls_num + 5) + j * (cls_num + 5) + 4];
                box_prob = sigmoid(box_prob);

                // 滤掉低置信度的候选框
                if (box_prob < prob_threshold)
                    continue;
                float x = feat[anchor * feat_h * feat_w * (cls_num + 5) + i * feat_w * (cls_num + 5) + j * (cls_num + 5) + 0];
                float y = feat[anchor * feat_h * feat_w * (cls_num + 5) + i * feat_w * (cls_num + 5) + j * (cls_num + 5) + 1];
                float w = feat[anchor * feat_h * feat_w * (cls_num + 5) + i * feat_w * (cls_num + 5) + j * (cls_num + 5) + 2];
                float h = feat[anchor * feat_h * feat_w * (cls_num + 5) + i * feat_w * (cls_num + 5) + j * (cls_num + 5) + 3];

                double max_prob = 0;
                int idx = 0;

                // 得到最大置信度的id
                for (int t = 5; t < cls_num + 5; ++t)
                {
                    double tp = feat[anchor * feat_h * feat_w * (cls_num + 5) + i * feat_w * (cls_num + 5) + j * (cls_num + 5) + t];
                    tp = sigmoid(tp);
                    if (tp > max_prob)
                    {
                        max_prob = tp;
                        idx = t;
                    }
                }

                // 滤掉低置信度的类
                float cof = box_prob * max_prob;
                if (cof < prob_threshold)
                    continue;

                // 转换结果至xywh
                x = (sigmoid(x) * 2 - 0.5 + j) * stride;
                y = (sigmoid(y) * 2 - 0.5 + i) * stride;
                w = pow(sigmoid(w) * 2, 2) * anchors[anchor_group * 6 + anchor * 2];
                h = pow(sigmoid(h) * 2, 2) * anchors[anchor_group * 6 + anchor * 2 + 1];
                // w = (pow(sigmoid(w) * 2, 2) * anchors[anchor_group * 6 + anchor * 2]) * 0.8;
                // h = (pow(sigmoid(h) * 2, 2) * anchors[anchor_group * 6 + anchor * 2 + 1]) * 0.8;
                
                float r_x = x - w / 2;
                float r_y = y - h / 2;

                // 存储结果
                Object obj;
                obj.rect.x = r_x;
                obj.rect.y = r_y;
                obj.rect.width = w;
                obj.rect.height = h;
                obj.label = idx - 5;
                obj.prob = cof;
                objects.push_back(obj);
            }
        }
    }
}

std::vector<Object> openvino_yolov7::detect(cv::Mat image, cv::Mat& infed_image) {
    infed_image = image.clone();
    std::vector<float> padding;
    cv::Mat boxed = letterbox(infed_image, img_h, img_w, padding);
    boxed.convertTo(boxed, CV_32FC3);

    ov::Tensor input_tensor(input_port.get_element_type(), input_port.get_shape(), (float *)boxed.data);
    infer_request.set_input_tensor(input_tensor);

    infer_request.infer();

    // 如果模型只有一个输出，那么可以直接通过get_output_tensor获取
    // 如果模型有多个输出，那么需要分别处理多尺度的输出
    std::vector<Object> proposals;
    if (output_num == 1)
    {
        // int total_num = 25200;
        int total_num = 2835;
        auto output_tensor = infer_request.get_output_tensor(0);
        const float *result = output_tensor.data<const float>();
        std::vector<Object> objects;
        for (int i = 0; i <= total_num - 1; i++)
        {
            double max_prob = 0;
            int idx = 0;
            float box_prob = result[i * 9 + 4];
            if (box_prob < prob_threshold)
                continue;
            for (int t = 5; t < 9; ++t)
            {
                double tp = result[i * 9 + t];
                if (tp > max_prob)
                {
                    max_prob = tp;
                    idx = t;
                }
                float cof = box_prob * max_prob;
                if (cof < prob_threshold)
                    continue;
                Object obj;
                obj.rect.x = result[i * 9 + 0] - result[i * 9 + 2] / 2;
                obj.rect.y = result[i * 9 + 1] - result[i * 9 + 3] / 2;
                obj.rect.width = result[i * 9 + 2];
                obj.rect.height = result[i * 9 + 3];
                obj.label = idx - 5;
                obj.prob = cof;
                objects.push_back(obj);
            }
        }
        proposals.insert(proposals.end(), objects.begin(), objects.end());
    }
    else
    {
        auto output_tensor_p8 = infer_request.get_output_tensor(0);
        const float *result_p8 = output_tensor_p8.data<const float>();
        auto output_tensor_p16 = infer_request.get_output_tensor(1);
        const float *result_p16 = output_tensor_p16.data<const float>();
        auto output_tensor_p32 = infer_request.get_output_tensor(2);
        const float *result_p32 = output_tensor_p32.data<const float>();

        std::vector<Object> objects8;
        std::vector<Object> objects16;
        std::vector<Object> objects32;
        
        generate_proposals(8, result_p8, prob_threshold, objects8);
        proposals.insert(proposals.end(), objects8.begin(), objects8.end());
        generate_proposals(16, result_p16, prob_threshold, objects16);
        proposals.insert(proposals.end(), objects16.begin(), objects16.end());
        generate_proposals(32, result_p32, prob_threshold, objects32);
        proposals.insert(proposals.end(), objects32.begin(), objects32.end());
    }

    std::vector<int> classIds;
    std::vector<float> confidences;
    std::vector<cv::Rect> boxes;

    for (size_t i = 0; i < proposals.size(); i++)
    {
        classIds.push_back(proposals[i].label);
        confidences.push_back(proposals[i].prob);
        boxes.push_back(proposals[i].rect);
    }

    std::vector<int> picked;

    // 非极大值抑制，过滤重叠的边界框
    cv::dnn::NMSBoxes(boxes, confidences, prob_threshold, nms_threshold, picked);

    float raw_h = infed_image.rows;
    float raw_w = infed_image.cols;
    float ratio_x = (float)raw_w / img_w;
    float ratio_y = (float)raw_h / img_h;
    // end = cv::getTickCount();

    std::vector<Object> results;

    for (size_t i = 0; i < picked.size(); i++)
    {
        int idx = picked[i];
        cv::Rect box = boxes[idx];
        cv::Rect scaled_box = scale_box(box, padding);
        drawPred(classIds[idx], confidences[idx], scaled_box, padding[2], raw_h, raw_w, infed_image, class_names);

        Object obj;
        obj.rect = scaled_box;
        obj.label = classIds[idx];
        obj.prob = confidences[idx];
        results.push_back(obj);
    }
    
    return results;

}

// std::vector<detect_result> openvino_yolov7::detect(cv::Mat image, cv::Mat& infed_image, int camera){
//     infed_image = image.clone();
//     std::vector<float> padding;
//     cv::Mat boxed = letterbox(infed_image, img_h, img_w, padding);
//     boxed.convertTo(boxed, CV_32FC3);

//     ov::Tensor input_tensor(input_port.get_element_type(), input_port.get_shape(), (float *)boxed.data);
//     infer_request.set_input_tensor(input_tensor);

//     infer_request.infer();

//     // 如果模型只有一个输出，那么可以直接通过get_output_tensor获取
//     // 如果模型有多个输出，那么需要分别处理多尺度的输出
//     std::vector<Object> proposals;
//     if (output_num == 1)
//     {
//         // int total_num = 25200;
//         int total_num = 2835;
//         auto output_tensor = infer_request.get_output_tensor(0);
//         const float *result = output_tensor.data<const float>();
//         std::vector<Object> objects;
//         for (int i = 0; i <= total_num - 1; i++)
//         {
//             double max_prob = 0;
//             int idx = 0;
//             float box_prob = result[i * 9 + 4];
//             if (box_prob < prob_threshold)
//                 continue;
//             for (int t = 5; t < 9; ++t)
//             {
//                 double tp = result[i * 9 + t];
//                 if (tp > max_prob)
//                 {
//                     max_prob = tp;
//                     idx = t;
//                 }
//                 float cof = box_prob * max_prob;
//                 if (cof < prob_threshold)
//                     continue;
//                 Object obj;
//                 obj.rect.x = result[i * 9 + 0] - result[i * 9 + 2] / 2;
//                 obj.rect.y = result[i * 9 + 1] - result[i * 9 + 3] / 2;
//                 obj.rect.width = result[i * 9 + 2];
//                 obj.rect.height = result[i * 9 + 3];
//                 obj.label = idx - 5;
//                 obj.prob = cof;
//                 objects.push_back(obj);
//             }
//         }
//         proposals.insert(proposals.end(), objects.begin(), objects.end());
//     }
//     else
//     {
//         auto output_tensor_p8 = infer_request.get_output_tensor(0);
//         const float *result_p8 = output_tensor_p8.data<const float>();
//         auto output_tensor_p16 = infer_request.get_output_tensor(1);
//         const float *result_p16 = output_tensor_p16.data<const float>();
//         auto output_tensor_p32 = infer_request.get_output_tensor(2);
//         const float *result_p32 = output_tensor_p32.data<const float>();

//         std::vector<Object> objects8;
//         std::vector<Object> objects16;
//         std::vector<Object> objects32;
        
//         generate_proposals(8, result_p8, prob_threshold, objects8);
//         proposals.insert(proposals.end(), objects8.begin(), objects8.end());
//         generate_proposals(16, result_p16, prob_threshold, objects16);
//         proposals.insert(proposals.end(), objects16.begin(), objects16.end());
//         generate_proposals(32, result_p32, prob_threshold, objects32);
//         proposals.insert(proposals.end(), objects32.begin(), objects32.end());
//     }

//     std::vector<int> classIds;
//     std::vector<float> confidences;
//     std::vector<cv::Rect> boxes;

//     for (size_t i = 0; i < proposals.size(); i++)
//     {
//         classIds.push_back(proposals[i].label);
//         confidences.push_back(proposals[i].prob);
//         boxes.push_back(proposals[i].rect);
//     }

//     std::vector<int> picked;

//     // 非极大值抑制，过滤重叠的边界框
//     cv::dnn::NMSBoxes(boxes, confidences, prob_threshold, nms_threshold, picked);

//     float raw_h = infed_image.rows;
//     float raw_w = infed_image.cols;
//     float ratio_x = (float)raw_w / img_w;
//     float ratio_y = (float)raw_h / img_h;
//     // end = cv::getTickCount();

//     std::vector<Object> results;
//     std::vector<detect_result> detected_results;

//     for (size_t i = 0; i < picked.size(); i++)
//     {
//         int idx = picked[i];
//         cv::Rect box = boxes[idx];
//         cv::Rect scaled_box = scale_box(box, padding);
//         drawPred(classIds[idx], confidences[idx], scaled_box, padding[2], raw_h, raw_w, infed_image, class_names);

//         Object obj;
//         obj.rect = scaled_box;
//         obj.label = classIds[idx];
//         obj.prob = confidences[idx];
//         results.push_back(obj);

//         detect_result rel;
//         rel.box = scaled_box;
//         rel.classId = classIds[idx];
//         rel.confidence = confidences[idx];
//         detected_results.push_back(rel);
//     }

//     return detected_results;
// }