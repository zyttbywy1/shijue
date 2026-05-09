#include "zf_common_headfile.h"
#include <string.h>

// 枚举类型，定义值的类型
typedef enum {
    VALUE_TYPE_INT,
    VALUE_TYPE_FLOAT
} ValueType;

// 扩展的菜单项结构体，支持子菜单（submenu）及子菜单长度（submenu_length）
typedef struct MenuItem {
    const char *title;               // 菜单项标题
    void *value;                     // 指向变量的指针（若无值则为 NULL）
    ValueType type;                  // 值的类型
    float min_value;                 // 最小值
    float max_value;                 // 最大值
    float step;                      // 步进值
    const struct MenuItem *submenu;  // 指向子菜单数组，若无子菜单则为 NULL
    int submenu_length;              // 子菜单项数量
} MenuItem;

// -------------------- 全局变量定义 --------------------

// 模式变量
int mode = 0;



// -------------------- 菜单项定义 --------------------

// 一级菜单项
MenuItem menu_level1[] = {
    {"Mode", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0},
    {"PID", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0},
    {"Option3", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0},
    {"Option4", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0},
    {"Option5", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0},
    {"Option6", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0},
    {"Option7", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0},
};
const int menu_level1_length = sizeof(menu_level1) / sizeof(menu_level1[0]);

// 二级菜单 for "Mode"
MenuItem menu_mode[] = {
    {"mode", &mode, VALUE_TYPE_INT, 0, 3, 1, NULL, 0},
    {"Back", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0}
};

// 二级菜单 for "PID"
MenuItem menu_pid_level2[] = {
    {"WheelPID", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0},
    {"AnglePID", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0},
    {"Back", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0}
};

// 三级菜单 for "WheelPID"
MenuItem menu_wheel_level3[] = {
    {"Wheel1", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0},
    {"Wheel2", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0},
    {"Wheel3", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0},
    {"Wheel4", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0},
    {"Back", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0}
};

// 四级菜单 for Wheel1~4 的 PID 参数
MenuItem menu_wheel1_params[] = {
    {"kp", &wheelPID[0].kp, VALUE_TYPE_FLOAT, 0, 300, 0.5, NULL, 0},
    {"ki", &wheelPID[0].ki, VALUE_TYPE_FLOAT, 0, 100, 0.01, NULL, 0},
    {"kd", &wheelPID[0].kd, VALUE_TYPE_FLOAT, 0, 500, 0.01, NULL, 0},
    {"Back", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0}
};

MenuItem menu_wheel2_params[] = {
    {"kp", &wheelPID[1].kp, VALUE_TYPE_FLOAT, 0, 300, 0.5, NULL, 0},
    {"ki", &wheelPID[1].ki, VALUE_TYPE_FLOAT, 0, 100, 0.01, NULL, 0},
    {"kd", &wheelPID[1].kd, VALUE_TYPE_FLOAT, 0, 500, 0.01, NULL, 0},
    {"Back", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0}
};

MenuItem menu_wheel3_params[] = {
    {"kp", &wheelPID[2].kp, VALUE_TYPE_FLOAT, 0, 300, 0.5, NULL, 0},
    {"ki", &wheelPID[2].ki, VALUE_TYPE_FLOAT, 0, 100, 0.01, NULL, 0},
    {"kd", &wheelPID[2].kd, VALUE_TYPE_FLOAT, 0, 500, 0.01, NULL, 0},
    {"Back", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0}
};

MenuItem menu_wheel4_params[] = {
    {"kp", &wheelPID[3].kp, VALUE_TYPE_FLOAT, 0, 300, 0.5, NULL, 0},
    {"ki", &wheelPID[3].ki, VALUE_TYPE_FLOAT, 0, 100, 0.01, NULL, 0},
    {"kd", &wheelPID[3].kd, VALUE_TYPE_FLOAT, 0, 500, 0.01, NULL, 0},
    {"Back", NULL, VALUE_TYPE_INT, 0, 0, 0, NULL, 0}
};

// -------------------- 菜单初始化函数 --------------------

// 关联所有菜单层级关系
void init_menu_structure(void) {
    // 关联一级菜单 "Mode"
    menu_level1[0].submenu = menu_mode;
    menu_level1[0].submenu_length = sizeof(menu_mode) / sizeof(menu_mode[0]);

    // 关联一级菜单 "PID"
    menu_level1[1].submenu = menu_pid_level2;
    menu_level1[1].submenu_length = sizeof(menu_pid_level2) / sizeof(menu_pid_level2[0]);

    // 关联 PID 二级菜单
    // WheelPID -> 四个轮子
    menu_pid_level2[0].submenu = menu_wheel_level3;
    menu_pid_level2[0].submenu_length = sizeof(menu_wheel_level3) / sizeof(menu_wheel_level3[0]);
    
    // AnglePID -> 暂未接入参数页，先置空
    menu_pid_level2[1].submenu = NULL;
    menu_pid_level2[1].submenu_length = 0;

    // 关联 WheelPID 三级菜单到四级参数调整
    menu_wheel_level3[0].submenu = menu_wheel1_params;
    menu_wheel_level3[0].submenu_length = sizeof(menu_wheel1_params) / sizeof(menu_wheel1_params[0]);
    
    menu_wheel_level3[1].submenu = menu_wheel2_params;
    menu_wheel_level3[1].submenu_length = sizeof(menu_wheel2_params) / sizeof(menu_wheel2_params[0]);
    
    menu_wheel_level3[2].submenu = menu_wheel3_params;
    menu_wheel_level3[2].submenu_length = sizeof(menu_wheel3_params) / sizeof(menu_wheel3_params[0]);
    
    menu_wheel_level3[3].submenu = menu_wheel4_params;
    menu_wheel_level3[3].submenu_length = sizeof(menu_wheel4_params) / sizeof(menu_wheel4_params[0]);
}

// -------------------- 多级菜单管理（基于栈结构） --------------------

#define MAX_MENU_LEVEL 4
static const MenuItem *menu_stack[MAX_MENU_LEVEL];
static int menu_length_stack[MAX_MENU_LEVEL];
static int selected_index_stack[MAX_MENU_LEVEL];
static int current_level = 0; // 当前菜单层级：0 表示一级菜单

// 箭头动画相关变量
static float arrow_y_position = 0;     // 箭头当前Y坐标位置
static float arrow_target_y = 0;       // 箭头目标Y坐标位置
static float arrow_smooth_factor = 0.3f; // 平滑系数，值越小移动越平滑但也越慢
static int last_arrow_y_pixel = 0;      // 上一帧箭头像素位置，用于局部重绘

// 按键边沿检测状态，避免使用阻塞延时导致动画掉帧
static bool key_prev_c13 = false;
static bool key_prev_c15 = false;
static bool key_prev_c20 = false;
static bool key_prev_c14 = false;
static bool key_prev_c18 = false;

static bool key_pressed_edge (gpio_pin_enum pin, bool *prev_state)
{
    bool pressed = (gpio_get_level(pin) == 0);
    bool edge = (pressed && !(*prev_state));
    *prev_state = pressed;
    return edge;
}

static void draw_menu_static (void)
{
    const MenuItem *current_menu = menu_stack[current_level];
    int menu_length = menu_length_stack[current_level];

    ips200_clear();
    for (int i = 0; i < menu_length; i++)
    {
        ips200_show_string(36, i * 16, current_menu[i].title);
        if (current_menu[i].value != NULL)
        {
            if (current_menu[i].type == VALUE_TYPE_INT)
                ips200_show_int(96, i * 16, *(int *)current_menu[i].value, 4);
            else if (current_menu[i].type == VALUE_TYPE_FLOAT)
                ips200_show_float(96, i * 16, *(float *)current_menu[i].value, 3, 3);
        }
    }
}

static void draw_arrow_only (int y_new)
{
    // 先擦除旧箭头，再绘制新箭头，避免整屏清除造成闪烁
    ips200_show_string(20, last_arrow_y_pixel, "  ");
    ips200_show_string(20, y_new, ">");
    last_arrow_y_pixel = y_new;
}

// 初始化菜单系统：初始化各菜单并设置根菜单为一级菜单
void menu_init(void) {
    init_menu_structure();
    current_level = 0;
    menu_stack[0] = menu_level1;
    menu_length_stack[0] = menu_level1_length;
    selected_index_stack[0] = 0;
    
    // 初始化箭头位置
    arrow_y_position = 0;
    arrow_target_y = 0;
    last_arrow_y_pixel = 0;
}

// 更新箭头动画
void update_arrow_animation(void) {
    // 计算目标位置
    arrow_target_y = selected_index_stack[current_level] * 16;
    
    // 平滑过渡：当前位置向目标位置靠近
    arrow_y_position = arrow_y_position + (arrow_target_y - arrow_y_position) * arrow_smooth_factor;
}

// 更新菜单动画效果
void update_menu_animation(void) {
    // 只在菜单模式并且箭头未到达目标位置时更新动画
    if (special_mode == 0) {
        update_arrow_animation();

        // 进入目标附近后吸附，避免浮点尾差导致永远抖动
        float diff = arrow_target_y - arrow_y_position;
        if (fabs(diff) < 0.25f) {
            arrow_y_position = arrow_target_y;
        }

        int y_new = (int)(arrow_y_position + 0.5f);
        if (y_new != last_arrow_y_pixel) {
            draw_arrow_only(y_new);
        }
    }
}

// 显示当前菜单界面
void display_menu(void) {
    draw_menu_static();
    draw_arrow_only((int)(arrow_y_position + 0.5f));
}

// 调整当前菜单项的数值（增加或减少）
void adjust_current_value(bool increase) {
    const MenuItem *current_menu = menu_stack[current_level];
    int idx = selected_index_stack[current_level];
    if (current_menu[idx].value == NULL)
        return;
    if (current_menu[idx].type == VALUE_TYPE_INT) {
        int *v = (int*)current_menu[idx].value;
        if (increase) {
            *v += (int)current_menu[idx].step;
            if (*v > (int)current_menu[idx].max_value)
                *v = (int)current_menu[idx].max_value;
        } else {
            *v -= (int)current_menu[idx].step;
            if (*v < (int)current_menu[idx].min_value)
                *v = (int)current_menu[idx].min_value;
        }
    } else if (current_menu[idx].type == VALUE_TYPE_FLOAT) {
        float *v = (float*)current_menu[idx].value;
        if (increase) {
            *v += current_menu[idx].step;
            if (*v > current_menu[idx].max_value)
                *v = current_menu[idx].max_value;
        } else {
            *v -= current_menu[idx].step;
            if (*v < current_menu[idx].min_value)
                *v = current_menu[idx].min_value;
        }
    }
}

// 全局变量，用于记录当前显示模式，0：菜单模式；1~3：特殊显示模式
int special_mode = 0;

// 按钮处理函数
void button_handler(void) {
    // 优先检测 C13 键：无论当前处于哪一层级都有效
    if (key_pressed_edge(C13, &key_prev_c13)) {
        ips200_clear();  // 切换模式前先清屏
        special_mode++;
        if (special_mode > 5)
            special_mode = 0;  // 循环切换：0→1→2→3→4→0

        // 切换到菜单模式时刷新菜单显示
        if (special_mode == 0) {
            // 重置箭头位置与当前选择项保持一致
            arrow_y_position = selected_index_stack[current_level] * 16;
            arrow_target_y = arrow_y_position;
            last_arrow_y_pixel = (int)(arrow_y_position + 0.5f);
            display_menu();
        }
        return;  // 切换模式后不处理其他按键
    }
    
    // 仅在菜单模式（special_mode == 0）下处理其他按键
    if (special_mode == 0) {
        const MenuItem *current_menu = menu_stack[current_level];
        int menu_length = menu_length_stack[current_level];
        bool menu_changed = false;
        
        if (key_pressed_edge(C15, &key_prev_c15)) {  // 上按钮
            if (selected_index_stack[current_level] > 0)
                selected_index_stack[current_level]--;
            else
                selected_index_stack[current_level] = menu_length - 1;
            menu_changed = true;
        } else if (key_pressed_edge(C20, &key_prev_c20)) {  // 下按钮
            if (selected_index_stack[current_level] < menu_length - 1)
                selected_index_stack[current_level]++;
            else
                selected_index_stack[current_level] = 0;
            menu_changed = true;
        } else if (key_pressed_edge(C14, &key_prev_c14)) {  // 确认按钮
            int idx = selected_index_stack[current_level];
            // 当选中 "Back" 项时直接返回上一级菜单
            if (strcmp(current_menu[idx].title, "Back") == 0) {
                if (current_level > 0) {
                    current_level--;
                    // 重置箭头位置与新菜单的当前选择项保持一致
                    arrow_y_position = selected_index_stack[current_level] * 16;
                    arrow_target_y = arrow_y_position;
                }
                menu_changed = true;
            }
            // 当选中可更改项时，确认键用于增加数值
            else if (current_menu[idx].value != NULL) {
                adjust_current_value(true);
                menu_changed = true;
            }
            // 当选中不可更改且存在子菜单时，进入子菜单
            else if (current_menu[idx].submenu != NULL && current_menu[idx].submenu_length > 0) {
                if (current_level < MAX_MENU_LEVEL - 1) {
                    current_level++;
                    menu_stack[current_level] = current_menu[idx].submenu;
                    menu_length_stack[current_level] = current_menu[idx].submenu_length;
                    selected_index_stack[current_level] = 0;
                    // 重置箭头位置与新菜单的当前选择项保持一致
                    arrow_y_position = 0;
                    arrow_target_y = 0;
                    last_arrow_y_pixel = 0;
                }
                menu_changed = true;
            }
        } else if (key_pressed_edge(C18, &key_prev_c18)) {  // 返回/减少按钮
            int idx = selected_index_stack[current_level];
            // 当选中不可更改项（包括 "Back"）时返回上一级菜单
            if (current_menu[idx].value == NULL) {
                if (current_level > 0) {
                    current_level--;
                    // 重置箭头位置与新菜单的当前选择项保持一致
                    arrow_y_position = selected_index_stack[current_level] * 16;
                    arrow_target_y = arrow_y_position;
                }
                menu_changed = true;
            }
            // 当选中可更改项时，返回键用于减少数值
            else {
                adjust_current_value(false);
                menu_changed = true;
            }
        }
        
        // 如果菜单状态发生变化，重新显示菜单
        if (menu_changed) {
            display_menu();
        }
    }
}



// // 主循环示例
// void main_loop(void) {
//     menu_init();
//     display_menu();
//     while (1) {
//         button_handler();
//         update_menu_animation();  // 更新菜单动画效果
//         // 可在此添加其他逻辑……
//     }
// }

// // 如需提供入口函数
// int main(void) {
//     // 系统及硬件初始化代码……
//     main_loop();
//     return 0;
// }
