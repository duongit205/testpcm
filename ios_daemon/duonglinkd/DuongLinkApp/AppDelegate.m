#import "AppDelegate.h"
#import <spawn.h>
#import <signal.h>

#define ONDEVICE_CFG_PATH @"/var/mobile/Library/Preferences/com.duonglink.ondevice.json"

extern char **environ;

@interface DLRootVC : UIViewController
@property (strong, nonatomic) UISwitch *swEnable;
@property (strong, nonatomic) UISlider *slX;
@property (strong, nonatomic) UISlider *slY;
@property (strong, nonatomic) UILabel *lblX;
@property (strong, nonatomic) UILabel *lblY;
@property (strong, nonatomic) UISegmentedControl *segPhase;
@property (strong, nonatomic) UISegmentedControl *segToggle;
@property (strong, nonatomic) UILabel *lblStatus;
@property (strong, nonatomic) NSMutableDictionary *cfg;
@end

@implementation DLRootVC

- (void)viewDidLoad {
    [super viewDidLoad];
    self.view.backgroundColor = [UIColor colorWithRed:0.06 green:0.08 blue:0.12 alpha:1.0];
    self.title = @"DuongLink 1.0.2 (iOS 16 JB)";

    UIScrollView *scroll = [[UIScrollView alloc] initWithFrame:self.view.bounds];
    scroll.autoresizingMask = UIViewAutoresizingFlexibleWidth | UIViewAutoresizingFlexibleHeight;
    [self.view addSubview:scroll];

    UIStackView *stack = [[UIStackView alloc] init];
    stack.axis = UILayoutConstraintAxisVertical;
    stack.spacing = 14.0;
    stack.translatesAutoresizingMaskIntoConstraints = NO;
    [scroll addSubview:stack];

    [NSLayoutConstraint activateConstraints:@[
        [stack.topAnchor constraintEqualToAnchor:scroll.contentLayoutGuide.topAnchor constant:20],
        [stack.leadingAnchor constraintEqualToAnchor:scroll.frameLayoutGuide.leadingAnchor constant:16],
        [stack.trailingAnchor constraintEqualToAnchor:scroll.frameLayoutGuide.trailingAnchor constant:-16],
        [stack.bottomAnchor constraintEqualToAnchor:scroll.contentLayoutGuide.bottomAnchor constant:-24],
    ]];

    UILabel *hdr = [self makeLabel:@"DuongLink On-Device (OTG / Bluetooth)" size:20 bold:YES color:[UIColor whiteColor]];
    [stack addArrangedSubview:hdr];

    self.lblStatus = [self makeLabel:@"Đang đọc cấu hình..." size:13 bold:NO color:[UIColor colorWithRed:0.65 green:0.78 blue:0.95 alpha:1.0]];
    self.lblStatus.numberOfLines = 0;
    [stack addArrangedSubview:self.lblStatus];

    // Row 1: Enable On-Device toggle
    UIStackView *rowEn = [[UIStackView alloc] init];
    rowEn.axis = UILayoutConstraintAxisHorizontal;
    rowEn.distribution = UIStackViewDistributionEqualSpacing;
    [rowEn addArrangedSubview:[self makeLabel:@"Bật chế độ OTG / Bluetooth" size:16 bold:YES color:[UIColor whiteColor]]];
    self.swEnable = [[UISwitch alloc] init];
    self.swEnable.onTintColor = [UIColor colorWithRed:0.18 green:0.55 blue:0.98 alpha:1.0];
    [rowEn addArrangedSubview:self.swEnable];
    [stack addArrangedSubview:rowEn];

    // Row 2: Sensitivity X
    self.lblX = [self makeLabel:@"Độ nhạy X: 0.000600" size:15 bold:YES color:[UIColor whiteColor]];
    [stack addArrangedSubview:self.lblX];
    self.slX = [[UISlider alloc] init];
    self.slX.minimumValue = 0.00005f;
    self.slX.maximumValue = 0.00200f;
    [self.slX addTarget:self action:@selector(onSliderChanged) forControlEvents:UIControlEventValueChanged];
    [stack addArrangedSubview:self.slX];

    // Row 3: Sensitivity Y
    self.lblY = [self makeLabel:@"Độ nhạy Y: 0.000300" size:15 bold:YES color:[UIColor whiteColor]];
    [stack addArrangedSubview:self.lblY];
    self.slY = [[UISlider alloc] init];
    self.slY.minimumValue = 0.00005f;
    self.slY.maximumValue = 0.00200f;
    [self.slY addTarget:self action:@selector(onSliderChanged) forControlEvents:UIControlEventValueChanged];
    [stack addArrangedSubview:self.slY];

    // Row 4: VSync Phase
    [stack addArrangedSubview:[self makeLabel:@"Pha VSync (ms):" size:15 bold:YES color:[UIColor whiteColor]]];
    self.segPhase = [[UISegmentedControl alloc] initWithItems:@[@"-6 ms", @"-2 ms", @"0 ms", @"+4 ms"]];
    self.segPhase.selectedSegmentIndex = 1;
    [stack addArrangedSubview:self.segPhase];

    // Row 5: Lock hotkey
    [stack addArrangedSubview:[self makeLabel:@"Phím khóa / mở chuột:" size:15 bold:YES color:[UIColor whiteColor]]];
    self.segToggle = [[UISegmentedControl alloc] initWithItems:@[@"ALT", @"TAB", @"CAPS"]];
    self.segToggle.selectedSegmentIndex = 0;
    [stack addArrangedSubview:self.segToggle];

    // Save button
    UIButton *btnSave = [UIButton buttonWithType:UIButtonTypeSystem];
    [btnSave setTitle:@"Lưu & Áp dụng ngay (0 Respring)" forState:UIControlStateNormal];
    btnSave.titleLabel.font = [UIFont boldSystemFontOfSize:16];
    btnSave.backgroundColor = [UIColor colorWithRed:0.16 green:0.52 blue:0.96 alpha:1.0];
    [btnSave setTitleColor:[UIColor whiteColor] forState:UIControlStateNormal];
    btnSave.layer.cornerRadius = 12.0;
    [btnSave.heightAnchor constraintEqualToConstant:48.0].active = YES;
    [btnSave addTarget:self action:@selector(onSave) forControlEvents:UIControlEventTouchUpInside];
    [stack addArrangedSubview:btnSave];

    [self loadConfig];
}

- (UILabel *)makeLabel:(NSString *)text size:(CGFloat)sz bold:(BOOL)b color:(UIColor *)c {
    UILabel *l = [[UILabel alloc] init];
    l.text = text;
    l.font = b ? [UIFont boldSystemFontOfSize:sz] : [UIFont systemFontOfSize:sz];
    l.textColor = c;
    return l;
}

- (void)onSliderChanged {
    self.lblX.text = [NSString stringWithFormat:@"Độ nhạy X: %.6f", self.slX.value];
    self.lblY.text = [NSString stringWithFormat:@"Độ nhạy Y: %.6f", self.slY.value];
}

- (void)loadConfig {
    NSData *d = [NSData dataWithContentsOfFile:ONDEVICE_CFG_PATH];
    NSDictionary *j = d ? [NSJSONSerialization JSONObjectWithData:d options:0 error:nil] : nil;
    self.cfg = [j isKindOfClass:[NSDictionary class]] ? [j mutableCopy] : [NSMutableDictionary dictionary];

    BOOL en = self.cfg[@"ondevice_enabled"] ? [self.cfg[@"ondevice_enabled"] boolValue] : NO;
    double sx = self.cfg[@"sens_x"] ? [self.cfg[@"sens_x"] doubleValue] : 0.00060;
    double sy = self.cfg[@"sens_y"] ? [self.cfg[@"sens_y"] doubleValue] : 0.00030;
    double ph = self.cfg[@"vsync_phase_ms"] ? [self.cfg[@"vsync_phase_ms"] doubleValue] : -2.0;
    NSString *tk = [self.cfg[@"toggle_key"] isKindOfClass:[NSString class]] ? [self.cfg[@"toggle_key"] uppercaseString] : @"ALT";
    NSArray *btns = [self.cfg[@"buttons"] isKindOfClass:[NSArray class]] ? self.cfg[@"buttons"] : @[];

    self.swEnable.on = en;
    self.slX.value = (float)sx;
    self.slY.value = (float)sy;
    [self onSliderChanged];

    if (ph <= -4.0) self.segPhase.selectedSegmentIndex = 0;
    else if (ph <= -1.0) self.segPhase.selectedSegmentIndex = 1;
    else if (ph <= 2.0) self.segPhase.selectedSegmentIndex = 2;
    else self.segPhase.selectedSegmentIndex = 3;

    if ([tk isEqualToString:@"TAB"]) self.segToggle.selectedSegmentIndex = 1;
    else if ([tk isEqualToString:@"CAPS"] || [tk isEqualToString:@"CAPSLOCK"]) self.segToggle.selectedSegmentIndex = 2;
    else self.segToggle.selectedSegmentIndex = 0;

    self.lblStatus.text = [NSString stringWithFormat:@"Đã nạp %lu phím map từ Windows/iPhone. Khi cắm PC (cáp USB), duonglinkd tự ưu tiên PC; rút PC sẽ chạy On-Device.", (unsigned long)btns.count];
}

- (void)onSave {
    static const double phases[4] = {-6.0, -2.0, 0.0, 4.0};
    NSArray *keys = @[@"ALT", @"TAB", @"CAPS"];
    self.cfg[@"ondevice_enabled"] = @(self.swEnable.on);
    self.cfg[@"sens_x"] = @((double)self.slX.value);
    self.cfg[@"sens_y"] = @((double)self.slY.value);
    self.cfg[@"vsync_phase_ms"] = @(phases[self.segPhase.selectedSegmentIndex]);
    self.cfg[@"toggle_key"] = keys[self.segToggle.selectedSegmentIndex];
    if (!self.cfg[@"orientation"]) self.cfg[@"orientation"] = @"landscape_left";

    NSData *out = [NSJSONSerialization dataWithJSONObject:self.cfg options:NSJSONWritingPrettyPrinted error:nil];
    if (out) {
        [out writeToFile:ONDEVICE_CFG_PATH atomically:YES];
    }

    // Gửi SIGHUP tới duonglinkd để nạp lại cấu hình ngay lập tức
    pid_t pid = 0;
    char *argv[] = {"killall", "-HUP", "duonglinkd", NULL};
    posix_spawnp(&pid, "killall", NULL, NULL, argv, environ);

    self.lblStatus.text = @"Đã lưu & gửi lệnh nạp lại cho duonglinkd! Bạn có thể vào game test ngay.";
}

@end

@implementation DLAppDelegate

- (BOOL)application:(UIApplication *)application didFinishLaunchingWithOptions:(NSDictionary *)launchOptions {
    self.window = [[UIWindow alloc] initWithFrame:[UIScreen mainScreen].bounds];
    UINavigationController *nav = [[UINavigationController alloc] initWithRootViewController:[[DLRootVC alloc] init]];
    self.window.rootViewController = nav;
    [self.window makeKeyAndVisible];
    return YES;
}

@end
