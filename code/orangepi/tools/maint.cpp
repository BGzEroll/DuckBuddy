#include "../io/bus.h"
// No raw UART or servo write API.
extern "C"
{
    static bus::port link_port;
    /** 独占打开维护端口，不申请运动权限。 */
    int connect_pdb()
    {
        return link_port.open_port();
    }
    /** 依次盘点全部舵机。 */
    int inventory(const uint8_t *ids, uint8_t *out)
    {
        return link_port.inventory(ids, out);
    }
    /** 执行 PDB 请求，核验指定长度的应答。 */
    int invoke(unsigned op, void *out, unsigned n, const void *in, unsigned size)
    {
        return link_port.call(op, out, n, in, size);
    }
    /** 查询是否仍存在未确认的总线事务。 */
    int blocked()
    {
        return link_port.blocked;
    }
}
