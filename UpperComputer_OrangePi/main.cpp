/*************************************/
// Author 胡城玮
/*************************************/

#include <iostream>
#include <thread>
#include <csignal>
#include <opencv2/opencv.hpp>


#include "param/param.hpp"
#include "thread/thread.h"
#include "include/serial_device.hpp"


//
//                       _oo0oo_
//                      o8888888o
//                      88" . "88
//                      (| -_- |)
//                      0\  =  /0
//                    ___/`---'\___
//                  .' \\|     |// '.
//                 / \\|||  :  |||// \
//                / _||||| -:- |||||- \
//               |   | \\\  -  /// |   |
//               | \_|  ''\---/''  |_/ |
//               \  .-\__  '-'  ___/-. /
//             ___'. .'  /--.--\  `. .'___
//          ."" '<  `.___\_<|>_/___.' >' "".
//         | | :  `- \`.;`\ _ /`;.`/ - ` : | |
//         \  \ `_.   \_ __\ /__ _/   .-` /  /
//     =====`-.____`.___ \_____/___.-`___.-'=====
//                       `=---='
//
//
//     ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
//
//               佛祖保佑         国一拿下
//
//
//

//        ┏┓　　　┏┓+ +
//　　　┏┛┻━━━┛┻┓ + +
//　　　┃　　　　　　　┃ 　
//　　　┃　　　━　　　┃ ++ + + +
//　　 ████━████ ┃+
//　　　┃　　　　　　　┃ +
//　　　┃　　　┻　　　┃
//　　　┃　　　　　　　┃ + +
//　　　┗━┓　　　┏━┛
//　　　　　┃　　　┃　　　　　　　　　　　
//　　　　　┃　　　┃ + + + +
//　　　　　┃　　　┃　　　　Codes are far away from bugs with the animal protecting　　　
//　　　　　┃　　　┃ + 　　　　神兽保佑,国一拿下　　
//　　　　　┃　　　┃
//　　　　　┃　　　┃　　+　　　　　　　　　
//　　　　　┃　 　　┗━━━┓ + +
//　　　　　┃ 　　　　　　　┣┓
//　　　　　┃ 　　　　　　　┏┛
//　　　　　┗┓┓┏━┳┓┏┛ + + + +
//　　　　　　┃┫┫　┃┫┫
//　　　　　　┗┻┛　┗┻┛+ + + +




void Set_Config(Config &config)
{
    Config cfg_pth;
    std::string jsonPath = "../param/config_choose.json";
    std::ifstream config_is(jsonPath);
    if (!config_is.good())
    {
        std::cout << "Error: Params file path:[" << jsonPath
                    << "] not find .\n";
        exit(-1);
    }

    nlohmann::json js_pth;
    config_is >> js_pth;

    try
    {
        cfg_pth = js_pth.get<Config>();
    }
    catch (const nlohmann::detail::exception &e)
    {
        std::cerr << "Json Params Parse failed :" << e.what() << '\n';
        exit(-1);
    }

    jsonPath = cfg_pth.jsonPth;
    nlohmann::json js_value;
    std::ifstream config_is2(jsonPath);
    if (!config_is2.good())
    {
        std::cout << "Error: Params file path:[" << jsonPath
                    << "] not find .\n";
        exit(-1);
    }
    config_is2 >> js_value;
    try
    {
        config = js_value.get<Config>();
    }
    catch (const nlohmann::detail::exception &e)
    {
        std::cerr << "Json Params Parse failed :" << e.what() << '\n';
        exit(-1);
    }
    cout << "--- steeringP:" << config.steering_p << " | steeringD:" << config.steering_d << endl;
    cout << "--- demandLow:" << config.speedLow << " | demandHigh:" << config.speedHigh
         << " | output unit: signed PWM percent" << endl;
}
int main()
{
    Config config;
    Set_Config(config);

    // PCB4 CH340N: use an explicit Linux path or discover the unique USB device.
    std::string serialDevice;
    try {
        validateSerialMapping(config.serial);
        serialDevice = icar_serial::resolveDevice(config.serial.device, config.ttyUsb);
    } catch (const std::exception &e) {
        std::cerr << "[Error] " << e.what() << std::endl;
        return -1;
    }
    shared_ptr<Uart> uart = make_shared<Uart>(
        serialDevice, config.serial.baudrate, config.serial.servo_mid);

    int ret = uart->open();
    if (ret != 0)
    {
        printf("[Error] Uart Open failed!\n");
        return -1;
    }

    if (config.serial.receive_pitch) uart->startReceive();
    if (!config.serial.motion_enabled)
        std::cout << "[Serial] Motion disabled: diagnostic zero frames, all outputs off.\n";
    std::signal(SIGINT, callbackSignal);
    std::signal(SIGTERM, callbackSignal);

    
    std::cout << config.speedDown << std::endl;
    Factory<TaskData> task_factory(3);
	Factory<TaskData> AI_task_factory(3);
	Factory<DebugData> debug_factory(5);
    if(!config.wifi_start)
    {
        for(int i = 5;i > 0;i--)
        {
            sleep(1);
            printf("%d\n",i);
        }
    }
    std::vector<PredictResult> predict_result;

    std::thread task_producer(&producer, std::ref(task_factory), std::ref(AI_task_factory), std::ref(config));

	std::thread AI_producer(&AIConsumer, std::ref(AI_task_factory), std::ref(predict_result), std::ref(config));

	std::thread task_consumer(&consumer, std::ref(task_factory), std::ref(debug_factory), std::ref(predict_result), std::ref(config), std::ref(uart));
	
    // std::thread uart_receive(&uartReceive,std::ref(uart));

    
    if (config.en_show) {
		std::thread debug_data_consumer(&debugDataConsumer, std::ref(debug_factory));
		debug_data_consumer.join();
	}

    
	task_producer.join();
    AI_producer.join();
    task_consumer.join();
    uart->close();
    // uart_receive.join();


    return communication_failed.load() ? 1 : 0;
}
