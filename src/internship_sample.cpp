#include <ros/ros.h>
#include <std_msgs/String.h>
#include <std_msgs/Float64.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Bool.h>

#include <sstream>

const static int NUM_AXIS = 4;                               //ショベルの動く軸(swing, boom, arm, bucket)の数
const static int SWING = 0, BOOM = 1, ARM = 2, BUCKET = 3;   //各軸のIDの定義
const static int MODE0 = 0, MODE1 = 1, MODE2 = 2, MODE3 = 3, MODE4 = 4, MODE5 = 5, MODE6 = 6, MODE7 = 7;; //各モードIDの定義
const static double SRES_ERROR = 0.1;                        //角度偏差の許容値（ここはビルドしなおさなくて済むよう、rosparamで設定できるのが望ましいが）
const static int D_N = 6;                                    //掘削回数

std::vector<double> joint_pos(NUM_AXIS); //各関節の現在角度計算
bool success = false;

std_msgs::Bool msg;

/* subscribe対象のメッセージを受信する度に一度実行される関数 */
void jointStateCallback(const sensor_msgs::JointState::ConstPtr &msg)
{
    //ここにはjoint_stateメッセージを受信した時に行う処理を計算記述する
    for (int i = 0; i < msg->name.size(); i++)
    {
        if (msg->name[i] == "swing_joint")
        {
            joint_pos[SWING] = msg->position[i];
        }
        else if (msg->name[i] == "boom_joint")
        {
            joint_pos[BOOM] = msg->position[i];
        }
        else if (msg->name[i] == "arm_joint")
        {
            joint_pos[ARM] = msg->position[i];
        }
        else if (msg->name[i] == "bucket_joint")
        {
            joint_pos[BUCKET] = msg->position[i];
        }
    }
}

void SuccessCallback(const std_msgs::Bool::ConstPtr &msg) /*続行or停止*/
{
        success = true;
}

int main(int argc, char **argv)
{
    std::vector<std_msgs::Float64> joint_cmd(NUM_AXIS); //各関節の目標角度
    std::vector<double> joint_error(NUM_AXIS); //各関節の目標角度と現在角度の差分
    double error_norm = 0.0;

    ros::init(argc, argv, "sample_node");
    ros::NodeHandle n;

    /* Publisherの宣言 */
    ros::Publisher swing_cmd_pub = n.advertise<std_msgs::Float64>("zx120/swing/cmd", 100);
    ros::Publisher boom_cmd_pub = n.advertise<std_msgs::Float64>("zx120/boom/cmd", 100);
    ros::Publisher arm_cmd_pub = n.advertise<std_msgs::Float64>("zx120/arm/cmd", 100);
    ros::Publisher bucket_cmd_pub = n.advertise<std_msgs::Float64>("zx120/bucket/cmd", 100);

    ros::Publisher bucket_pidhandle_pub = n.advertise<std_msgs::Bool>("zx120/bucket/pid_enable",100);

    /* Subscriberの宣言 */
    ros::Subscriber joint_state_sub = n.subscribe("zx120/joint_states", 100, jointStateCallback);
    ros::Subscriber enable = n.subscribe("chatter", 100, SuccessCallback);
    


    /* While loopが回る周期 [Hz] */
    ros::Rate loop_rate(20);

    int count = 0;
    int end_count = 0;
    int mode = MODE0; //最初の状態機械をMODE0とする


    joint_cmd[SWING].data = 0.0;
    joint_cmd[BOOM].data = -1.0;
    joint_cmd[ARM].data = 1.0;
    joint_cmd[BUCKET].data = 0.0;

    while (ros::ok())
    {
        // ROS_INFO("msg=%f", joint_pos_cmd[SWING].data);

        /* 各関節誤差のnorm値を計算する */
        for (int i = 0; i < NUM_AXIS; i++)
        {
            joint_error[i] = joint_cmd[i].data - joint_pos[i];
            error_norm += pow(joint_error[i], 2.0);
        }
        error_norm = sqrt(error_norm);

        switch (mode)
        {
        case MODE0:
            joint_cmd[SWING].data = 0.0;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.0;
            joint_cmd[BUCKET].data = -0.3;
            

            /* 状態機械の遷移条件と遷移先の状態機械を記述する */
            if (error_norm < SRES_ERROR)
            {        
                ++count;

                if(count > 40)
                {
                    mode = MODE1;
                    count = 0;
                }

            }

            break; 

        case MODE1:
            joint_cmd[SWING].data = 1.57 - (0.26 * end_count); //15度ずつずらす
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.0;
            joint_cmd[BUCKET].data = -0.3;


            /* 状態機械の遷移条件と遷移先の状態機械を記述する */
            if (error_norm < SRES_ERROR)
            {
                ++count;

                if(count > 40)
                {
                    mode = MODE2;
                    count = 0;
                }
            }
            break;

        case MODE2:
            joint_cmd[SWING].data = 1.57 - (0.26 * end_count);
            joint_cmd[BOOM].data = -0.2;
            joint_cmd[ARM].data = 0.9;
            joint_cmd[BUCKET].data = -0.3;

            /* 状態機械の遷移条件と遷移先の状態機械を記述する */
            if (error_norm - 0.05 < SRES_ERROR)
            {
                ++count;

                if(count > 40)
                {
                    mode = MODE3;
                    count = 0;
                }
            }
            break;

        case MODE3:
            joint_cmd[SWING].data = 1.57 - (0.26 * end_count);
            joint_cmd[BOOM].data = -0.15;
            joint_cmd[ARM].data = 1.2;
            joint_cmd[BUCKET].data = 2.3;

            /* 状態機械の遷移条件と遷移先の状態機械を記述する */
            if (error_norm - 0.12 < SRES_ERROR) /*閾値の緩和*/
            {
                ++count;

                if(count > 40)
                {
                    mode = MODE4;
                    count = 0;
                    msg.data = false;
                    bucket_pidhandle_pub.publish(msg);
                }
            }
            break;

        case MODE4:
            joint_cmd[SWING].data = 1.57 - (0.26 * end_count);
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.4;
            joint_cmd[BUCKET].data = 2.3;

            /* 状態機械の遷移条件と遷移先の状態機械を記述する */
            if (error_norm < SRES_ERROR) 
            {
                ++count;

                if(count > 40)
                {
                    mode = MODE5;
                    count = 0;
                }
            }
            break;

        case MODE5:
            joint_cmd[SWING].data = -2.0;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.4;
            joint_cmd[BUCKET].data = 2.3;

            /* 状態機械の遷移条件と遷移先の状態機械を記述する */
            if (error_norm < SRES_ERROR)
            {
                ++count;

                if(count > 40)
                {
                    mode = MODE6;
                    count = 0;
                    msg.data = true;
                    bucket_pidhandle_pub.publish(msg);
                }
            }
            break;

        case MODE6:
            joint_cmd[SWING].data = -2.0;
            joint_cmd[BOOM].data = -1.0;
            joint_cmd[ARM].data = 1.2;
            joint_cmd[BUCKET].data = 0;

            /* 状態機械の遷移条件と遷移先の状態機械を記述する */
            if (error_norm < SRES_ERROR)
            {           
                ++count;

                if(end_count < D_N && success == true)
                {
                    if(count > 40)
                    {
                        mode = MODE1;
                        end_count += 1;
                        count = 0;
                    }
                } 
                else
                {
                    if(count > 40)
                    {
                        mode = MODE7;
                        success = false;
                        end_count += 1;
                    }

                }
            }


            break;


        case MODE7:

             if(success == true)
             {
                mode = MODE1;
                count = 0; 
             }

             else
             {
                ROS_INFO("Sample motion completes!");
             }
        
            break;

        default:
            ROS_WARN("mode has undefined value!");
            break;
        }

        /* 各関節の目標角度をROSメッセージとしてPublishする処理 */
        swing_cmd_pub.publish(joint_cmd[SWING]);
        boom_cmd_pub.publish(joint_cmd[BOOM]);
        arm_cmd_pub.publish(joint_cmd[ARM]);
        bucket_cmd_pub.publish(joint_cmd[BUCKET]);


        

        /* 表示させたい情報をROS_INFO関数でターミナル上へテキスト出力する */
        ROS_INFO("error_norm=%f, mode=%d ,end_count = %d, count = %d", error_norm, mode, end_count, count);

        ros::spinOnce();
        loop_rate.sleep();
        error_norm = 0.0; /* error_normのクリア */
    }

    return 0; //プログラム終了
}