#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/of.h>
#include <linux/fs.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/uaccess.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/math64.h>


#define DRIVER_NAME "bmp280_driver"
#define DRIVER_CLASS "bmp280_class"

#define BMP280_REG_CALIB        0x88 /* 24 bytes: T1..T3, P1..P9 */
#define BMP280_REG_ID           0xD0
#define BMP280_REG_RESET        0xE0
#define BMP280_REG_STATUS       0xF3
#define BMP280_REG_CTRL_MEAS    0xF4
#define BMP280_REG__DATA        0xF7 /* press[3] + temp[3] */

#define BMP280_CHIP_ID          0x58
#define BMP280_RESET_CMD        0xB6
#define BMP280_STATUS_MEASURING BIT(3)  /* osrs_t x2(010) | osrs_p x16(101) | modo forced(01) */
#define BMP280_CTRL_FORCED      0x55
#define BMP280_MEAS_MS          50      /* Tempo maximo ~45 ms com essa configuracao */


static unsigned int qnh_pa = 101325; /* Pressao ao nivel do mar em Pa */
module_param(qnh_pa, uint, 0644);
MODULE_PARM_DESC(qnh_pa, "Pressao ao nivel do mar em Pa (Padrao: 101325)");


struct bmp280_calib {
    u16 T1;
    u16 T2, T3;
    u16 P1;
    s16 P2, P3, P4, P5, P6, P7, P8, P9;
};


struct bmp280 {
    struct i2c_client *client;
    struct bmp280_calib cal;
    struct mutex lock;
    struct cdev cdev;
    struct class *class;
    dev_t dev_nr;
};


/*===========================CALCULOS===============================*/
static s32 bmp280_comp_temp(const struct bmp280_calib *c, s32 adc_T, s32 *t_fine)
{
	s32 var1, var2;

	var1 = (((adc_T >> 3) - ((s32)c->T1 << 1)) * (s32)c->T2) >> 11;
	var2 = (((((adc_T >> 4) - (s32)c->T1) * ((adc_T >> 4) - (s32)c->T1)) >> 12)
		* (s32)c->T3) >> 14;
	*t_fine = var1 + var2;
	return (*t_fine * 5 + 128) >> 8;
}


/* Retorna pressão em Pa no formato Q24.8 
(ver datasheet: https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp280-ds001.pdf )*/
static u32 bmp280_comp_press(const struct bmp280_calib *c, s32 adc_P, s32 t_fine)
{
	s64 var1, var2, p;

	var1 = (s64)t_fine - 128000;
	var2 = var1 * var1 * (s64)c->P6;
	var2 += (var1 * (s64)c->P5) << 17;
	var2 += (s64)c->P4 << 35;
	var1 = ((var1 * var1 * (s64)c->P3) >> 8) + ((var1 * (s64)c->P2) << 12);
	var1 = (((s64)1 << 47) + var1) * (s64)c->P1 >> 33;
	if (var1 == 0)
		return 0;

	p = 1048576 - adc_P;
	p = div64_s64(((p << 31) - var2) * 3125, var1);
	var1 = ((s64)c->P9 * (p >> 13) * (p >> 13)) >> 25;
	var2 = ((s64)c->P8 * p) >> 19;
	p = ((p + var1 + var2) >> 8) + ((s64)c->P7 << 4);
	return (u32)p;
}


/* Pressão (Pa) da atmosfera padrão ISA (International Standard Atmosphere) a cada 250 m, de -500 m a 5000 m */
static const u32 isa_pa[] = {
    107478, 104365, 101325, 98358, 95461, 92634, 89875, 87182,
	84556, 81994, 79495, 77058, 74683, 72366, 70109, 67908,
	65764, 63675, 61640, 59658, 57728, 55849, 54020,
};

#define ISA_H0           (-500)  /* Altitude inicial (m) */
#define ISA_STEP         250
#define ISA_N            ((int)ARRAY_SIZE(isa_pa))


/*
 * Altitude em metros. A pressão é normalizada pelo ajuste do altimetro
 * (QNH) é interpolada linearmente na tabela ISA (erro < 1 m).
*/
static int bmp280_altitude(u32 p_pa, u32 qnh){
    u32 pn;
    int i;

    if(!qnh) 
        qnh=101325; /* Padrao: 1013.25 hPa */
    pn = (u32)div_u64((u64)p_pa * 101325, qnh); /* Pressao normalizada (Pa) */

    if(pn >= isa_pa[0]) return ISA_H0; /* Altitude menor que -500 m */

    for(i=0; i<ISA_N - 1; i++){
        if(pn >= isa_pa[i + 1]) return ISA_H0 + i * ISA_STEP + (int)div_u64((u64)(isa_pa[i] - pn) * ISA_STEP, (isa_pa[i] - isa_pa[i + 1]));
    }
    return ISA_H0 + (ISA_N - 1) * ISA_STEP; /* Altitude maior que 5000 m */
}

/*===========================FIM DOS CALCULOS / ACESSO AO I2C===========================*/
/* Leitura de len bytes a partir de reg: uma transferencia com 2 mensagens */
static int bmp280_read_regs(struct i2c_client *client, u8 reg, u8 *buf, size_t len){
    struct i2c_msg msgs[2] = {
        { .addr = client->addr, .flags = 0, .len = 1, .buf = &reg },
        { .addr = client->addr, .flags = I2C_M_RD, .len = len, .buf = buf },
    };
    int ret = i2c_transfer(client->adapter, msgs, 2);
    if(ret < 0) return ret;
    return ret == 2 ? 0 : -EIO;
}


static int bmp280_write_reg(struct i2c_client *client, u8 reg, u8 val){
    u8 buf[2] = { reg, val };
    struct i2c_msg msg = { .addr = client->addr, .flags = 0, .len = 2, .buf = buf };
    int ret = i2c_transfer(client->adapter, &msg, 1);

    if(ret < 0) return ret;
    return ret == 1 ? 0 : -EIO;
}


static int bmp280_load_calib(struct bmp280 *bmp){
    u8 d[24];
    int ret;

    ret = bmp280_read_regs(bmp->client, BMP280_REG_CALIB, d, sizeof(d));
    if(ret) return ret;

	bmp280->cal.T1 = (u16)(d[1] << 8 | d[0]);
	bmp280->cal.T2 = (s16)(d[3] << 8 | d[2]);
	bmp280->cal.T3 = (s16)(d[5] << 8 | d[4]);
	bmp280->cal.P1 = (u16)(d[7] << 8 | d[6]);
	bmp280->cal.P2 = (s16)(d[9] << 8 | d[8]);
	bmp280->cal.P3 = (s16)(d[11] << 8 | d[10]);
	bmp280->cal.P4 = (s16)(d[13] << 8 | d[12]);
	bmp280->cal.P5 = (s16)(d[15] << 8 | d[14]);
	bmp280->cal.P6 = (s16)(d[17] << 8 | d[16]);
	bmp280->cal.P7 = (s16)(d[19] << 8 | d[18]);
	bmp280->cal.P8 = (s16)(d[21] << 8 | d[20]);
	bmp280->cal.P9 = (s16)(d[23] << 8 | d[22]);
	return 0;
}


/* Uma medição completa: temperatura em centésimos de grau Celsius e pressão em Pascal */
static int bmp280_measure(struct bmp280 *bmp, int *temp_c, u32 *press_pa){
    u8 d[6], st;
    s32 adc_p, adc_t, t_fine;
    int ret, i;

    ret = bmp280_write_reg(bmp->client, BMP280_REG_CTRL_MEAS, BMP280_CTRL_FORCED);
    if(ret) return ret;

    msleep(BMP280_MEAS_MS);
    for(i = 0; i < 5; i++){
        ret = bmp280_read_regs(bmp->client, BMP280_REG_STATUS, &st, 1);
        if(ret) return ret;
        if(!(st & BMP280_STATUS_MEASURING)) break;
        msleep(10);
    }

    if(i == 5) return -ETIMEDOUT;

    ret = bmp280_read_regs(bmp->client, BMP280_REG__DATA, d, sizeof(d));
    if(ret) return ret;

    adc_p = (d[0] << 12) | (d[1] << 4) | (d[2] >> 4);
    adc_t = (d[3] << 12) | (d[4] << 4) | (d[5] >> 4);

    *temp_c = bmp280_comp_temp(&bmp->cal, adc_t, &t_fine);
    *press_pa = bmp280_comp_press(&bmp->cal, adc_p, t_fine) >> 8;
    return 0;
}


/* ============================ DISPOSITIVO /dev ============================ */

static int bmp280_open(struct inode *inode, struct file *f)
{
	f->private_data = container_of(inode->i_cdev, struct bmp280, cdev);
	return 0;
}

static ssize_t bmp280_read(struct file *f, char __user *buf, size_t len, loff_t *off)
{
	struct bmp280 *b = f->private_data;
	u32 press;
	int temp, alt, n, ret;
	const char *sign;
	char out[64];

	if (*off)
		return 0;

	if (mutex_lock_interruptible(&b->lock))
		return -ERESTARTSYS;
	ret = bmp280_measure(b, &temp, &press);
	mutex_unlock(&b->lock);
	if (ret)
		return ret;

	alt = bmp280_altitude(press, READ_ONCE(qnh_pa));

	sign = temp < 0 ? "-" : "";
	if (temp < 0)
		temp = -temp;

	n = scnprintf(out, sizeof(out), "T=%s%d.%02d C P=%u.%02u hPa A=%d m\n",
		      sign, temp / 100, temp % 100,
		      press / 100, press % 100, alt);

	if (len < n)
		return -EINVAL;
	if (copy_to_user(buf, out, n))
		return -EFAULT;

	*off += n;
	return n;
}

static const struct file_operations fops = {
	.owner = THIS_MODULE,
	.open  = bmp280_open,
	.read  = bmp280_read,
};

/* Kernel 6.1: o parametro dev nao tem const */
static char *bmp280_devnode(struct device *dev, umode_t *mode)
{
	if (mode)
		*mode = 0444;
	return NULL;
}

/* ============================ PROBE / REMOVE ============================ */

static int bmp280_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct device *d;
	struct bmp280 *b;
	u8 id;
	int ret;

	b = devm_kzalloc(dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->client = client;
	mutex_init(&b->lock);

	ret = bmp280_read_regs(client, BMP280_REG_ID, &id, 1);
	if (ret)
		return dev_err_probe(dev, ret, "sem resposta no I2C\n");
	if (id != BMP280_CHIP_ID)
		return dev_err_probe(dev, -ENODEV, "chip id 0x%02x (esperado 0x58)\n", id);

	ret = bmp280_write_reg(client, BMP280_REG_RESET, BMP280_RESET_CMD);
	if (ret)
		return ret;
	msleep(10);

	ret = bmp280_load_calib(b);
	if (ret)
		return dev_err_probe(dev, ret, "falha ao ler a calibracao\n");

	ret = alloc_chrdev_region(&b->dev_nr, 0, 1, DRIVER_NAME);
	if (ret)
		return ret;

	cdev_init(&b->cdev, &fops);
	b->cdev.owner = THIS_MODULE;
	ret = cdev_add(&b->cdev, b->dev_nr, 1);
	if (ret)
		goto err_region;

	b->class = class_create(THIS_MODULE, DRIVER_CLASS);
	if (IS_ERR(b->class)) {
		ret = PTR_ERR(b->class);
		goto err_cdev;
	}
	b->class->devnode = bmp280_devnode;

	d = device_create(b->class, NULL, b->dev_nr, NULL, DRIVER_NAME);
	if (IS_ERR(d)) {
		ret = PTR_ERR(d);
		goto err_class;
	}

	i2c_set_clientdata(client, b);
	dev_info(dev, "BMP280 ok, major=%d minor=%d\n",
		 MAJOR(b->dev_nr), MINOR(b->dev_nr));
	return 0;

err_class:
	class_destroy(b->class);
err_cdev:
	cdev_del(&b->cdev);
err_region:
	unregister_chrdev_region(b->dev_nr, 1);
	return ret;
}

static void bmp280_remove(struct i2c_client *client)
{
	struct bmp280 *b = i2c_get_clientdata(client);

	device_destroy(b->class, b->dev_nr);
	class_destroy(b->class);
	cdev_del(&b->cdev);
	unregister_chrdev_region(b->dev_nr, 1);
}

static const struct of_device_id bmp280_of_match[] = {
	{ .compatible = "bmp280" },
	{ }
};
MODULE_DEVICE_TABLE(of, bmp280_of_match);

/* Kernel 6.1: probe de 1 argumento se chama probe_new */
static struct i2c_driver bmp280_driver = {
	.driver = {
		.name = DRIVER_NAME,
		.of_match_table = bmp280_of_match,
	},
	.probe_new = bmp280_probe,
	.remove    = bmp280_remove,
};
module_i2c_driver(bmp280_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("YAGO JOSÉ BARROS CAETANO e Tiago Norberto de Andrade Junior");
MODULE_DESCRIPTION("Driver I2C do BMP280 com altimetria barometrica - Raspberry Pi 4");
